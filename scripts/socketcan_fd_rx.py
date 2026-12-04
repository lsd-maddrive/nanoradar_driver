#!/usr/bin/env python3
"""Print received SocketCAN frames with wire DLC and payload in hex."""

import argparse
import sys

import can


FD_LENGTHS = (*range(9), 12, 16, 20, 24, 32, 48, 64)


def format_frame(frame):
    dlc = FD_LENGTHS.index(len(frame.data)) if frame.is_fd else frame.dlc
    width = 8 if frame.is_extended_id else 3
    kind = "FD" if frame.is_fd else "RTR" if frame.is_remote_frame else "CAN"
    return (f"timestamp={frame.timestamp:.6f} id={frame.arbitration_id:0{width}X} "
            f"type={kind} dlc={dlc} len={len(frame.data)} "
            f"data={frame.data.hex().upper()}")


def point_records(frame):
    """Decode XYZ from the SR75 4DGUI v1.2.4 point export layout."""
    if (frame.is_extended_id or frame.arbitration_id != 0x701
            or not frame.is_fd or len(frame.data) % 8):
        return

    for offset in range(0, len(frame.data), 8):
        record = frame.data[offset:offset + 8]
        if record[:3] == b"\xCC\xCC\xCC":
            continue
        index, high, shared, low, height_high, height_shared = record[:6]
        forward = (((high << 5) | (shared >> 3)) - 2000) * 0.05
        lateral = ((((shared & 7) << 8) | low) - 1000) * 0.05
        height = (((height_high << 2) | (height_shared >> 6)) - 320) * 0.05
        yield index, forward, lateral, height


def format_points(frame):
    records = list(point_records(frame))
    if not records:
        return None

    rows = [f"SR75 · {frame.timestamp:.6f} · 0x701",
            "Index  Forward (m)  Lateral (m)  Height (m)"]
    for index, forward, lateral, height in records:
        rows.append(f"{index:>5}  {forward:>11.2f}  {lateral:>11.2f}  {height:>10.2f}")
    return "\n".join(rows)


def publish_cloud(bus, node, running):
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
    from std_msgs.msg import Header

    publisher = node.create_publisher(PointCloud2, "/radar/point_cloud", qos_profile_sensor_data)
    points = []
    previous_boundary = None
    while running():
        frame = bus.recv(timeout=0.1)
        if frame is None or frame.is_error_frame or frame.is_remote_frame:
            continue
        if (frame.is_fd and not frame.is_extended_id
                and frame.arbitration_id == 0x600 and len(frame.data) == 8):
            if (previous_boundary is not None
                    and 0 < frame.timestamp - previous_boundary <= 0.3 and points):
                header = Header(stamp=node.get_clock().now().to_msg(), frame_id="radar_link")
                publisher.publish(create_cloud_xyz32(header, points))
            previous_boundary = frame.timestamp
            points.clear()
        elif (previous_boundary is not None
                and 0 <= frame.timestamp - previous_boundary <= 0.3 and len(points) + 8 <= 1500):
            points.extend((x, -lateral, z) for _, x, lateral, z in point_records(frame))


def publish_ros(bus, formatter, topic, cloud=False):
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = rclpy.create_node("sr75_point_cloud" if cloud else "sr75_raw_can")
        try:
            if cloud:
                publish_cloud(bus, node, rclpy.ok)
            else:
                publisher = node.create_publisher(String, topic, 100)
                while rclpy.ok():
                    frame = bus.recv(timeout=0.1)
                    if frame is not None and not frame.is_error_frame:
                        payload = formatter(frame)
                        if payload is not None:
                            publisher.publish(String(data=payload))
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("interface", help="SocketCAN interface, for example can0")
    parser.add_argument("--ros", action="store_true", help="Publish on /radar/raw_can")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--rviz", action="store_true", help="Publish PointCloud2 on /radar/point_cloud")
    mode.add_argument("--points", action="store_true",
                        help="Show XYZ coordinates from SR75 0x701 frames")
    args = parser.parse_args()
    formatter = format_points if args.points else format_frame
    topic = "/radar/points_preview" if args.points else "/radar/raw_can"
    try:
        with can.Bus(interface="socketcan", channel=args.interface,
                     fd=True, ignore_config=True) as bus:
            if args.ros or args.rviz:
                publish_ros(bus, formatter, topic, cloud=args.rviz)
            else:
                for frame in bus:
                    if not frame.is_error_frame:
                        payload = formatter(frame)
                        if payload is not None:
                            print(payload, flush=True)
    except (KeyboardInterrupt, BrokenPipeError):
        return 0
    except (OSError, can.CanError) as exc:
        print(exc, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
