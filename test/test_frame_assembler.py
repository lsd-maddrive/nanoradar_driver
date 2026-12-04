from nanoradar_driver.frame_assembler import FrameAssembler
from nanoradar_driver.radar_decoder import ObjectPart


def part(object_id, second=False):
    return ObjectPart(object_id, second, bytes([object_id | (128 if second else 0)]) + bytes(7))


def test_pairs_publish_once_and_orphan_is_counted():
    assembler = FrameAssembler(0.02)
    assert assembler.push(part(7), 1.0) is None
    assert assembler.push(part(7, True), 1.01).object_id == 7
    assert assembler.push(part(7, True), 1.011) is None
    assert assembler.incomplete == 1


def test_interrupted_pair_never_matches_by_id_alone():
    assembler = FrameAssembler(0.02)
    assembler.push(part(7), 1.0)
    assembler.push(part(8), 1.001)
    assert assembler.push(part(7, True), 1.002) is None
    assert assembler.push(part(8, True), 1.003) is None
    assert assembler.incomplete == 4


def test_timeout_late_half_and_disconnect():
    assembler = FrameAssembler(0.02)
    assembler.push(part(7), 1.0)
    assembler.expire(1.03)
    assert assembler.push(part(7, True), 1.04) is None
    assembler.push(part(7), 2.0)
    assembler.reset()
    assert assembler.push(part(7, True), 2.01) is None
    assert assembler.incomplete == 4


def test_timestamp_discontinuity():
    assembler = FrameAssembler(0.02)
    assembler.push(part(7), 2.0)
    assert assembler.push(part(7, True), 1.0) is None
    assert assembler.incomplete == 2
