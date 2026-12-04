"""Own the receive-only SocketCAN socket and manage reconnection."""

from pathlib import Path
import socket
import time

import can


class CanInterface:
    def __init__(self, channel: str, fd: bool, retry_interval: float):
        self.channel = channel
        self.fd = fd
        self.retry_interval = retry_interval
        self.bus = None
        self.ifindex = None
        self.next_retry = 0.0
        self.error = ""
        self.disconnects = 0

    def ensure_connected(self, now: float) -> bool:
        if self.bus is None and now < self.next_retry:
            return False
        try:
            index = socket.if_nametoindex(self.channel)
            flags = Path("/sys/class/net", self.channel, "flags").read_text()
            if not int(flags, 16) & 1:  # Linux IFF_UP
                raise OSError("CAN interface is administratively down")
            if self.bus is not None and index != self.ifindex:
                raise OSError("CAN interface was replaced")
            if self.bus is None:
                self.bus = can.Bus(interface="socketcan", channel=self.channel,
                                   fd=self.fd, ignore_config=True)
                # python-can 4.x can log a setsockopt failure and still return a bus.
                if self.fd and not self.bus.socket.getsockopt(
                    socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES
                ):
                    raise OSError("SocketCAN RAW_FD_FRAMES unavailable")
                self.ifindex = index
            self.error = ""
        except (OSError, can.CanError) as exc:
            self._failed(exc)
        return self.bus is not None

    def receive(self):
        try:
            return self.bus.recv(timeout=0.0)
        except (OSError, can.CanError) as exc:
            self._failed(exc)
            return None

    def _failed(self, exc):
        self.error = str(exc)
        self.disconnects += int(self.bus is not None)
        self.close()
        self.next_retry = time.monotonic() + self.retry_interval

    def close(self):
        if self.bus is not None:
            bus, self.bus = self.bus, None
            bus.shutdown()
