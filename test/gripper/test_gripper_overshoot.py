"""实测位置越过夹持或张开目标时，保留原始编码器反馈和物理开度。"""

import struct

import pytest

from .test_gripper_2080 import (
    _CLOSED,
    _DISABLE,
    _GRIP,
    _GRIP_GOAL,
    _MAX_OPEN,
    _OPEN,
    _OPEN_GOAL,
    _OPEN_MM,
    _until,
)
from .test_gripper_2080 import station as station


@pytest.mark.parametrize(
    "observed", [_CLOSED, _CLOSED - 1, _GRIP_GOAL - 31, _GRIP_GOAL]
)
def test_below_calibration_clamps_opening_only(station, observed):
    pair = station.connect()
    _until(pair, lambda s: pair.ready)
    station.msg.value = 15
    _until(pair, lambda s: s["follower_goal"] == _GRIP_GOAL)
    struct.pack_into("<H", station.port.reg, 56, observed)
    sample = _until(pair, lambda s: s["follower_count"] == observed)
    assert sample["follower_opening"] == sample["follower_mm"] == 0
    assert sample["grip_requested"] is True and sample["follower_goal"] == _GRIP_GOAL
    station.msg.value = 30
    released = _until(pair, lambda s: s["follower_count"] == _OPEN_GOAL)
    assert released["follower_opening"] == 1
    assert released["follower_mm"] == pytest.approx(_OPEN_MM)
    assert station.port.writes[-3:] == [_GRIP, _DISABLE, _OPEN]


@pytest.mark.parametrize(
    "observed, width_mm", [(1076, 133.5), (_MAX_OPEN, 178), (_MAX_OPEN + 1, 178)]
)
def test_beyond_open_goal_still_reports_physical_width(station, observed, width_mm):
    pair = station.connect()
    _until(pair, lambda s: pair.ready)
    before = station.port.writes.copy()
    struct.pack_into("<H", station.port.reg, 56, observed)
    sample = _until(pair, lambda s: s["follower_count"] == observed)
    assert sample["follower_goal"] == _OPEN_GOAL
    assert sample["follower_opening"] == 1
    assert sample["follower_mm"] == pytest.approx(width_mm)
    assert station.port.writes == before
