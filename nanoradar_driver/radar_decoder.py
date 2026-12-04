# SPDX-License-Identifier: Apache-2.0
# Bit extraction adapted from radar_interface, Copyright 2025 Eemil Kulmala, University of Oulu.

from dataclasses import dataclass
from math import nan

OBJECT_CAN_ID = 0x701
SR73F_OBJECT_CAN_ID = 0x60B
SR73F_STATUS_CAN_ID = 0x60A


@dataclass(frozen=True)
class ObjectPart:
    object_id: int
    is_second: bool
    data: bytes


@dataclass(frozen=True)
class RadarObject:
    object_id: int
    x: float
    y: float
    z: float
    longitudinal_velocity: float
    lateral_velocity: float = nan


def decode_sr73f_object(data: bytes) -> RadarObject:
    """Decode the payload of an SR73F Object General frame."""
    longitudinal = ((data[1] << 5) | (data[2] >> 3)) * 0.2 - 500.0
    lateral = (((data[2] & 7) << 8) | data[3]) * 0.2 - 204.6
    longitudinal_velocity = ((data[4] << 2) | (data[5] >> 6)) * 0.25 - 128.0
    lateral_velocity = (((data[5] & 0x3F) << 3) | (data[6] >> 5)) * 0.25 - 64.0
    return RadarObject(data[0], longitudinal, lateral, 0.0,
                       longitudinal_velocity, lateral_velocity)


def decode_part(message) -> ObjectPart | None:
    """Ignore unrelated CAN identifiers and validate the known object record."""
    if message.is_extended_id or message.arbitration_id != OBJECT_CAN_ID:
        return None
    if message.is_remote_frame or len(message.data) != 8 or message.dlc != 8:
        raise ValueError("Expected eight data bytes for SR75 object part")
    data = bytes(message.data)
    return ObjectPart(data[0] & 0x7F, bool(data[0] & 0x80), data)


def decode_object(first: ObjectPart, second: ObjectPart) -> RadarObject:
    a, b = first.data, second.data
    x = ((a[1] << 5) | (a[2] >> 3)) * 0.05 - 100.0
    right = (((a[2] & 7) << 8) | a[3]) * 0.05 - 50.0
    speed = ((a[4] << 2) | (a[5] >> 6)) * 0.25 - 128.0
    z = ((b[1] << 2) | (b[2] >> 6)) * 0.1 - 30.0
    return RadarObject(first.object_id, x, -right, z, speed)
