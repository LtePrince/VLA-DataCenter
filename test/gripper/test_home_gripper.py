"""双臂到 HOME 后左爪的运动、回读和卸力，使用内存串口。"""

import struct
import time

import pytest

from vla_datacenter.runtime.gripper.home import open_home_release

from .test_gripper_2080 import (
    _CONTACT,
    _DISABLE,
    _GRIP_GOAL,
    _MAX_OPEN,
    _OPEN,
    _OPEN_GOAL,
)
from .test_gripper_2080 import station as station


def _finish(home):
    deadline = time.monotonic() + 2
    while time.monotonic() < deadline:
        if home.step(lambda: None):
            return
        time.sleep(0.005)
    pytest.fail("未在期限内完成 HOME 张开")


@pytest.mark.parametrize("position", [_CONTACT, 547, _OPEN_GOAL, _MAX_OPEN])
def test_only_open_after_home_and_confirm_release(station, position):
    port = station.port
    port.reg[40] = 1
    struct.pack_into("<H", port.reg, 42, _GRIP_GOAL)
    struct.pack_into("<H", port.reg, 60, 200)
    with open_home_release(lambda: None) as home:
        # 卸力后开度可以变化。张开时不应重新使能原有夹持目标。
        struct.pack_into("<H", port.reg, 56, position)
        assert port.writes == [_DISABLE] and not port.reg[40]
        _finish(home)
        writes = port.writes.copy()
        assert writes[-2:] == [_OPEN, _DISABLE]
        assert writes.count(_OPEN) == 1 and not port.reg[40]
        assert bytes((40, 1)) not in writes
        assert home.step(lambda: None)
    assert port.writes == writes and not port.is_open
    station.sdk.init_effector.assert_not_called()


@pytest.mark.parametrize(
    ("register", "value", "reason"),
    [(31, 1, "偏移"), (33, 3, "位置模式"), (62, 140, "电压"), (65, 1, "故障")],
)
def test_invalid_state_at_arrival_prevents_opening(station, register, value, reason):
    with open_home_release(lambda: None) as home:
        station.port.reg[register] = value
        with pytest.raises(RuntimeError, match=reason):
            home.step(lambda: None)
    assert station.port.writes == [_DISABLE]


def test_overload_disables_once_without_replaying_motion(station):
    station.port.obstruct_open = True
    with open_home_release(lambda: None) as home:
        with pytest.raises(RuntimeError, match="负载"):
            _finish(home)
        with pytest.raises(RuntimeError):
            home.step(lambda: None)
    writes = station.port.writes
    assert writes.count(_OPEN) == 1 and writes[-2:] == [_OPEN, _DISABLE]
    assert not station.port.reg[40]


def test_unconfirmed_final_release_never_reports_completion(station, monkeypatch):
    port = station.port
    write = port.write

    def ignore_disable(request):
        size = write(request)
        if request[5:-1] == _DISABLE:
            port.reg[40] = 1
        return size

    with pytest.raises(RuntimeError, match="未确认夹爪失能"):
        with open_home_release(lambda: None) as home:
            monkeypatch.setattr(port, "write", ignore_disable)
            _finish(home)
    assert not port.is_open and port.reg[40]
    assert port.writes.count(_OPEN) == 1 and port.writes[-2:] == [_OPEN, _DISABLE]
