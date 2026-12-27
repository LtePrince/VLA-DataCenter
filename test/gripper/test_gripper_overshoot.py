"""薄物体夹持可能越过全闭标定点，原始反馈仍须完整记录。"""

import struct

import pytest

from .test_gripper_2080 import _DISABLE, _GRIP, _GRIP_GOAL, _OPEN, _until
from .test_gripper_2080 import station as station


@pytest.mark.parametrize("observed", [1921, 1920, 1790, _GRIP_GOAL])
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
    released = _until(pair, lambda s: s["follower_count"] == 2722)
    assert released["follower_opening"] == 1 and released["follower_mm"] == 179
    assert station.port.writes[-3:] == [_GRIP, _DISABLE, _OPEN]
