import can
import pytest

from nanoradar_driver.radar_decoder import decode_object, decode_part


def message(payload, **kwargs):
    fields = {"arbitration_id": 0x701, "is_extended_id": False}
    return can.Message(data=bytes.fromhex(payload), **(fields | kwargs))


@pytest.mark.parametrize("fd", [False, True])
def test_reference_bit_layout_and_rep103(fd):
    # Raw X=2200, right=1030, Vx=502, Z=312. ROS Y reverses right.
    first = decode_part(message("07 44 C4 06 7D 80 00 00", is_fd=fd))
    second = decode_part(message("87 4E 00 00 00 00 00 00", is_fd=fd))
    assert (first.object_id, first.is_second, second.object_id, second.is_second) == (
        7, False, 7, True,
    )
    obj = decode_object(first, second)
    assert (obj.x, obj.y, obj.z, obj.longitudinal_velocity) == pytest.approx(
        (10.0, -1.5, 1.2, -2.5),
    )


def test_unrelated_identifier_and_extended_alias_are_ignored():
    assert decode_part(message("00", arbitration_id=0x702)) is None
    assert decode_part(message("00", is_extended_id=True)) is None


@pytest.mark.parametrize("frame", [
    message("00"), message("00" * 12, is_fd=True),
    message("00" * 8, dlc=7), message("", is_remote_frame=True, dlc=8),
])
def test_invalid_length_or_remote(frame):
    with pytest.raises(ValueError):
        decode_part(frame)
