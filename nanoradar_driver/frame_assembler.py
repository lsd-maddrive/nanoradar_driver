from .radar_decoder import (
    SR73F_OBJECT_CAN_ID, SR73F_STATUS_CAN_ID, ObjectPart, RadarObject, decode_object,
    decode_sr73f_object,
)


class Sr73fScanAssembler:
    """Collect Object General frames following the Object List Status."""

    def __init__(self, timeout: float):
        self.timeout = timeout
        self.started = None
        self.expected = 0
        self.objects: list[RadarObject] = []
        self.incomplete = 0

    def reset(self):
        if self.started is not None:
            self.incomplete += 1
        self.started = None
        self.objects = []

    def expire(self, timestamp: float):
        if self.started is not None and timestamp - self.started > self.timeout:
            self.reset()

    def push(self, message) -> list[RadarObject] | None:
        can_id = message.arbitration_id
        if message.is_extended_id or can_id not in (SR73F_STATUS_CAN_ID, SR73F_OBJECT_CAN_ID):
            return None
        if message.is_fd or message.is_remote_frame or message.dlc != 8 or len(message.data) != 8:
            raise ValueError("Expected eight classic CAN data bytes for SR73F frame")
        self.expire(message.timestamp)
        if can_id == SR73F_STATUS_CAN_ID:
            self.reset()
            self.expected = message.data[0]
            if self.expected == 0:
                return []
            self.started = message.timestamp
        elif self.started is not None:
            self.objects.append(decode_sr73f_object(message.data))
            if len(self.objects) == self.expected:
                objects, self.objects = self.objects, []
                self.started = None
                return objects
        return None


class FrameAssembler:
    """Assemble consecutive 0→1 parts of a single object update."""

    def __init__(self, timeout: float):
        self.timeout = timeout
        self.pending: tuple[ObjectPart, float] | None = None
        self.incomplete = 0

    def reset(self):
        if self.pending is not None:
            self.incomplete += 1
            self.pending = None

    def expire(self, timestamp: float):
        if self.pending is not None and timestamp - self.pending[1] > self.timeout:
            self.reset()

    def push(self, part: ObjectPart, timestamp: float) -> RadarObject | None:
        self.expire(timestamp)
        if not part.is_second:
            self.reset()
            self.pending = (part, timestamp)
            return None

        if self.pending is not None:
            first, first_timestamp = self.pending
            if first.object_id == part.object_id and timestamp >= first_timestamp:
                self.pending = None
                return decode_object(first, part)

        self.reset()
        self.incomplete += 1
        return None
