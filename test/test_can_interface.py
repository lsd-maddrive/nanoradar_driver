import time
from pathlib import Path
from unittest.mock import Mock

import can

from nanoradar_driver import can_interface


def test_reopen_after_interface_replacement(monkeypatch):
    first, second = Mock(), Mock()
    first.socket.getsockopt.return_value = 1
    second.socket.getsockopt.return_value = 1
    socket_factory = Mock(side_effect=[first, second])
    monkeypatch.setattr(can_interface.can, "Bus", socket_factory)
    monkeypatch.setattr(can_interface.socket, "if_nametoindex", Mock(side_effect=[2, 9, 9]))
    monkeypatch.setattr(Path, "read_text", lambda self: "0x1")
    transport = can_interface.CanInterface("can-test", True, 1)
    assert transport.ensure_connected(time.monotonic())
    assert transport.bus is first
    assert not transport.ensure_connected(time.monotonic())
    first.shutdown.assert_called_once()
    assert not transport.ensure_connected(time.monotonic())
    assert transport.ensure_connected(transport.next_retry)
    assert transport.bus is second
    second.recv.side_effect = can.CanOperationError("device gone")
    assert transport.receive() is None
    assert transport.disconnects == 2
    second.shutdown.assert_called_once()


def test_candump_log_preserves_frame_format(tmp_path):
    path = tmp_path / "capture.log"
    original = can.Message(timestamp=1, channel="can-test", arbitration_id=0x701,
                           is_extended_id=True, is_fd=True, bitrate_switch=True,
                           data=bytes(range(12)))
    with can.Logger(path) as writer:
        writer.on_message_received(original)
    with can.LogReader(path) as reader:
        replayed = next(iter(reader))
    assert original.equals(replayed)
