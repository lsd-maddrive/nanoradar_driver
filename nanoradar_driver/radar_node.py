from math import hypot, isfinite
from pathlib import Path
import time
from uuid import uuid4

import can
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from radar_msgs.msg import RadarScan, RadarTracks
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from visualization_msgs.msg import MarkerArray

from .can_interface import CanInterface
from .frame_assembler import FrameAssembler, Sr73fScanAssembler
from .pointcloud_converter import markers, object_scan, pointcloud, tracks
from .radar_decoder import decode_part


DEFAULTS = {
    "radar_model": "sr75",
    "can_interface": "can0", "can_fd": True, "frame_id": "radar_link",
    "radar_mode": "object", "publish_pointcloud": True, "publish_radar_scan": False,
    "publish_tracks": True, "publish_markers": True, "min_range": 0.0,
    "max_range": 40.0, "min_height": -2.0, "max_height": 2.0,
    "connection_timeout": 1.0, "diagnostics_frequency": 1.0,
    "pair_timeout": 0.020, "reconnect_interval": 1.0,
    "log_raw_can": False, "raw_can_path": "sr75.log", "debug": False,
}


class RadarNode(Node):
    def __init__(self, *, parameter_overrides=None):
        super().__init__("nanoradar_driver", parameter_overrides=parameter_overrides)
        self.config = {
            key: self.declare_parameter(key, value, ParameterDescriptor(read_only=True)).value
            for key, value in DEFAULTS.items()
        }
        p = self.config
        self.validate_config()
        self.is_sr73f = p["radar_model"] == "sr73f"
        self.assembler = (Sr73fScanAssembler(p["connection_timeout"]) if self.is_sr73f
                          else FrameAssembler(p["pair_timeout"]))
        self.transport = CanInterface(p["can_interface"], p["can_fd"], p["reconnect_interval"])
        self.session_id = uuid4()
        self.lifetime = Duration(seconds=min(0.25, p["connection_timeout"])).to_msg()
        self.received = self.invalid = self.decode_errors = self.completed = self.filtered = 0
        self.last_can = self.last_object = None
        self.last_stats = (time.monotonic(), 0, 0)
        self.log_error = ""
        self.raw_log = can.Logger(p["raw_can_path"], append=True) if p["log_raw_can"] else None

        topics = (
            ("pointcloud", "points", PointCloud2), ("radar_scan", "scan", RadarScan),
            ("tracks", "tracks", RadarTracks), ("markers", "markers", MarkerArray),
        )
        self.outputs = {
            key: self.create_publisher(message, f"radar/{topic}", qos_profile_sensor_data)
            for key, topic, message in topics if p[f"publish_{key}"]
        }
        self.diagnostics = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.005, self.poll, clock=self.steady_clock)
        self.create_timer(1.0 / p["diagnostics_frequency"], self.report, clock=self.steady_clock)

    def validate_config(self):
        p = self.config
        if p["radar_model"] not in ("sr75", "sr73f"):
            raise ValueError("radar_model must be sr75 or sr73f")
        if p["radar_mode"] != "object":
            raise ValueError("radar_mode must be object")
        channel = p["can_interface"]
        if not channel or channel in (".", "..") or "/" in channel or not p["frame_id"]:
            raise ValueError("Set a CAN interface name and a nonempty frame_id")
        for key in ("connection_timeout", "diagnostics_frequency", "pair_timeout",
                    "reconnect_interval", "min_range", "max_range", "min_height", "max_height"):
            if not isfinite(p[key]):
                raise ValueError(f"{key} must be finite")
        for key in ("connection_timeout", "diagnostics_frequency", "pair_timeout",
                    "reconnect_interval"):
            if p[key] <= 0:
                raise ValueError(f"{key} must be positive")
        if not 0 <= p["min_range"] <= p["max_range"] or p["min_height"] > p["max_height"]:
            raise ValueError("Invalid range or height limits")
        if p["log_raw_can"] and Path(p["raw_can_path"]).suffix != ".log":
            raise ValueError("raw_can_path must have a .log extension for candump format")

    def poll(self):
        if not self.transport.ensure_connected(time.monotonic()):
            self.assembler.reset()
            self.last_can = self.last_object = None
            return

        # Bound work per callback so diagnostics can run under a saturated bus.
        for _ in range(256):
            message = self.transport.receive()
            if message is None:
                if self.transport.bus is None:
                    self.assembler.reset()
                    self.last_can = self.last_object = None
                else:
                    self.assembler.expire(time.time())
                break
            self.process(message)

    def process(self, message):
        self.received += 1
        if self.raw_log is not None:
            try:
                self.raw_log.on_message_received(message)
            except OSError as exc:
                self.log_error = str(exc)
                self.get_logger().error(f"Raw CAN logging failed: {exc}")
                self.close_log()
        if message.is_error_frame:
            self.invalid += 1
            self.assembler.reset()
            return

        self.last_can = time.monotonic()
        try:
            if self.is_sr73f:
                objects = self.assembler.push(message)
            else:
                part = decode_part(message)
                obj = self.assembler.push(part, message.timestamp) if part is not None else None
                objects = [obj] if obj is not None else None
        except ValueError as exc:
            self.invalid += 1
            self.decode_errors += 1
            self.assembler.reset()
            if self.config["debug"]:
                self.get_logger().debug(str(exc))
            return
        if objects is not None:
            self.completed += len(objects)
            self.last_object = self.last_can
            self.publish_objects(objects)

    def publish_objects(self, objects):
        p = self.config
        visible = [
            obj for obj in objects
            if p["min_range"] <= hypot(obj.x, obj.y, obj.z) <= p["max_range"]
            and p["min_height"] <= obj.z <= p["max_height"]
        ]
        self.filtered += len(objects) - len(visible)
        if not visible and not self.is_sr73f:
            return
        header = Header(frame_id=p["frame_id"], stamp=self.get_clock().now().to_msg())
        if "pointcloud" in self.outputs:
            self.outputs["pointcloud"].publish(pointcloud(header, visible))
        if "radar_scan" in self.outputs:
            self.outputs["radar_scan"].publish(object_scan(header, visible))
        if "tracks" in self.outputs:
            self.outputs["tracks"].publish(tracks(header, visible, self.session_id))
        if "markers" in self.outputs:
            self.outputs["markers"].publish(
                markers(header, visible, self.lifetime, f"{p['radar_model']}_objects"))

    def report(self):
        now = time.monotonic()
        prev_time, prev_received, prev_completed = self.last_stats
        elapsed = now - prev_time
        self.last_stats = (now, self.received, self.completed)
        can_age = now - self.last_can if self.last_can is not None else None
        timeout = self.config["connection_timeout"]
        connected = self.transport.bus is not None
        model = self.config["radar_model"].upper()
        status = DiagnosticStatus(name=f"{self.get_fully_qualified_name()}: {model}",
                                  hardware_id=self.transport.channel)
        if not connected:
            status.level, status.message = DiagnosticStatus.ERROR, self.transport.error or "Connecting"
        elif can_age is None or can_age > timeout:
            status.level, status.message = DiagnosticStatus.STALE, "No recent CAN data"
        elif self.last_object is None or now - self.last_object > timeout:
            status.level = DiagnosticStatus.WARN
            status.message = ("No recent complete SR73F scans" if self.is_sr73f
                              else "No recent complete object pairs")
        elif self.log_error:
            status.level, status.message = DiagnosticStatus.WARN, "Raw CAN logging failed"
        else:
            status.level = DiagnosticStatus.OK
            status.message = ("Receiving SR73F scans" if self.is_sr73f
                              else "Receiving SR75 object pairs")
        values = {
            "can_connected": connected, "can_fd": self.transport.fd,
            "can_age_sec": "unavailable" if can_age is None else f"{can_age:.3f}",
            "can_messages_per_sec": f"{(self.received - prev_received) / elapsed:.2f}",
            "complete_object_updates_per_sec": f"{(self.completed - prev_completed) / elapsed:.2f}",
            "can_messages": self.received, "invalid_can_frames": self.invalid,
            "decode_errors": self.decode_errors,
            ("incomplete_scans" if self.is_sr73f else "incomplete_object_pairs"):
                self.assembler.incomplete,
            "detected_object_updates": self.completed,
            "detected_object_updates_in_interval": self.completed - prev_completed,
            "filtered_object_updates": self.filtered, "can_disconnects": self.transport.disconnects,
            "raw_log_error": self.log_error,
        }
        status.values = [KeyValue(key=key, value=str(value)) for key, value in values.items()]
        array = DiagnosticArray(status=[status])
        array.header.stamp = self.get_clock().now().to_msg()
        self.diagnostics.publish(array)

    def close_log(self):
        if self.raw_log is not None:
            log, self.raw_log = self.raw_log, None
            try:
                log.stop()
            except OSError as exc:
                self.log_error = str(exc)
                self.get_logger().error(f"Closing raw CAN log failed: {exc}")

    def destroy_node(self):
        self.transport.close()
        self.close_log()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = RadarNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if node is not None:
                node.destroy_node()
        except KeyboardInterrupt:
            pass
        finally:
            rclpy.try_shutdown()
