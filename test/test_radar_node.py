import time
from unittest.mock import Mock

import can
import pytest
import rclpy
from rclpy.parameter import Parameter

from nanoradar_driver.pointcloud_converter import OBJECT_POINT
from nanoradar_driver.radar_node import RadarNode


@pytest.fixture
def node():
    rclpy.init()
    try:
        radar = RadarNode(parameter_overrides=[Parameter("publish_radar_scan", value=True)])
        try:
            yield radar
        finally:
            radar.destroy_node()
    finally:
        rclpy.try_shutdown()


def test_publications_require_a_valid_pair(node):
    outputs = {name: Mock() for name in node.outputs}
    node.outputs = outputs
    now = time.time()

    def feed(payload, offset, **flags):
        node.process(can.Message(
            timestamp=now + offset, arbitration_id=0x701, is_extended_id=False,
            data=bytes.fromhex(payload), **flags,
        ))

    feed("07 44 C4 06 7D 80 00 00", 0)
    feed("87", 0.001)
    feed("87 4E 00 00 00 00 00 00", 0.002)
    assert node.decode_errors == 1
    for publisher in outputs.values():
        publisher.publish.assert_not_called()

    feed("07 44 C4 06 7D 80 00 00", 0.05)
    feed("87 4E 00 00 00 00 00 00", 0.051, is_fd=True)

    cloud = outputs["pointcloud"].publish.call_args.args[0]
    assert cloud.header.frame_id == "radar_link"
    assert [field.name for field in cloud.fields] == ["x", "y", "z", "object_id"]
    assert OBJECT_POINT.unpack(bytes(cloud.data)) == pytest.approx((10, -1.5, 1.2, 7))
    track = outputs["tracks"].publish.call_args.args[0].tracks[0]
    assert track.velocity.x == -2.5
    assert outputs["markers"].publish.call_args.args[0].markers[0].id == 7
    assert outputs["radar_scan"].publish.call_args.args[0].returns[0].azimuth < 0
    for publisher in outputs.values():
        publisher.publish.assert_called_once()
