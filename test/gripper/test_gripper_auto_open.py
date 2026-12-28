"""只有回弹到休止位并张开完成，手柄才可以触发夹持。"""

import struct

import pytest

from vla_datacenter.runtime.gripper import pair as grippers

from .test_gripper_2080 import (
    _DISABLE,
    _GRIP,
    _GRIP_GOAL,
    _OPEN,
    _OPEN_GOAL,
    _OPEN_MM,
    _until,
)
from .test_gripper_2080 import station as station


@pytest.mark.parametrize("angle", [11.2, 19.5, 24.26, 40, 55.48, 57.5, 90])
def test_held_at_start_cannot_move_left(station, angle):
    station.msg.value = angle
    pair = station.connect()
    for _ in range(3):
        sample = pair.step()
        assert sample["follower_phase"] == "opening"
        assert not pair.ready and sample["grip_requested"] is None
    assert not station.port.writes
    station.msg.value = 56.49
    _until(pair, lambda s: pair.ready)
    assert station.port.writes.count(_OPEN) == 1
    assert _GRIP not in station.port.writes


def test_settling_does_not_remember_a_press(station, monkeypatch):
    monkeypatch.setattr(grippers, "_SETTLE", 5.0)
    pair = station.connect()
    for angle in (56.49, 12, 12, 56.49):
        station.msg.value = angle
        assert pair.step()["grip_requested"] is None
        assert not station.port.writes
    station.sdk.move_gripper_deg.assert_not_called()
    monkeypatch.setattr(grippers, "_SETTLE", 0.0)
    _until(pair, lambda s: pair.ready)
    assert station.port.writes[-1] == _OPEN and _GRIP not in station.port.writes


@pytest.mark.parametrize("enabled", [0, 1])
def test_initial_position_and_old_goal_need_not_match(station, enabled):
    station.port.reg[40] = enabled
    struct.pack_into("<H", station.port.reg, 42, _GRIP_GOAL)
    struct.pack_into("<H", station.port.reg, 56, 600)
    pair = station.connect()
    sample = _until(pair, lambda s: pair.ready)
    assert sample["follower_count"] == _OPEN_GOAL
    assert sample["follower_mm"] == pytest.approx(_OPEN_MM)
    assert station.port.writes.count(_DISABLE) == enabled
    assert _GRIP not in station.port.writes


def test_initial_open_overload_never_arms(station):
    station.port.obstruct_open = True
    pair = station.connect()
    with pytest.raises(RuntimeError, match="负载持续超过 30%，已失能"):
        _until(pair, lambda s: pair.ready)
    assert not pair.ready and not station.port.reg[40]
    assert station.port.writes[-2:] == [_OPEN, _DISABLE]
