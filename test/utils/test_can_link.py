"""用内存替身检查 SocketCAN 的订阅、读写隔离和异常退出。"""

import sys
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock

import pytest

from vla_datacenter.utils.communication.can_link import CANLink


class _CanError(Exception):
    pass


@pytest.fixture
def backend(monkeypatch):
    bus = MagicMock()
    bus.__enter__.return_value = bus
    factory = Mock(return_value=bus)
    monkeypatch.setitem(
        sys.modules, "can", SimpleNamespace(Bus=factory, CanError=_CanError)
    )
    return bus, factory


def test_passive_link_filters_and_rejects_transmission(backend):
    bus, factory = backend
    session = CANLink.open("sim", (0x2A5, 0x2A6))
    factory.assert_not_called()
    with session as link:
        factory.assert_called_once_with(
            interface="socketcan",
            channel="sim",
            ignore_config=True,
            can_filters=[
                {"can_id": 0x2A5, "can_mask": 0x7FF, "extended": False},
                {"can_id": 0x2A6, "can_mask": 0x7FF, "extended": False},
            ],
        )
        assert link.recv(0.04) is bus.recv.return_value
        bus.recv.assert_called_once_with(timeout=0.04)
        with pytest.raises(PermissionError):
            link.send(Mock())
        bus.send.assert_not_called()
    bus.__exit__.assert_called_once()


def test_active_link_releases_after_send_failure_without_retry(backend):
    bus, _ = backend
    frame = Mock()
    bus.send.side_effect = _CanError("CAN offline")
    with pytest.raises(OSError, match="CAN offline"):
        with CANLink.open("sim", (0x4AF,), writable=True) as link:
            link.send(frame)
    bus.send.assert_called_once_with(frame, timeout=0.01)
    bus.__exit__.assert_called_once()
