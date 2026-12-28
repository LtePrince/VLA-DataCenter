"""右爪扳机的触发边界、回差和有效角度范围。"""

import json

import pytest

from .test_gripper_2080 import _DISABLE, _GRIP, _GRIP_GOAL, _OPEN, _OPEN_GOAL, _until
from .test_gripper_2080 import station as station


@pytest.mark.parametrize("press, release", [(19.5, 24.26), (15, 30), (28, 40)])
def test_trigger_uses_inclusive_configured_thresholds(station, press, release):
    settings = json.loads(station.path.read_bytes())
    settings["trigger"] = {"press_deg": press, "release_deg": release}
    station.path.write_text(json.dumps(settings))
    pair = station.connect()
    _until(pair, lambda s: pair.ready)
    middle = (press + release) / 2
    for angle in (middle, press + 0.01):
        station.msg.value = angle
        assert pair.step()["grip_requested"] is False
    station.msg.value = press
    _until(pair, lambda s: s["follower_goal"] == _GRIP_GOAL)
    for angle in (middle, release - 0.01):
        station.msg.value = angle
        assert pair.step()["grip_requested"] is True
    station.msg.value = release
    _until(pair, lambda s: s["follower_count"] == _OPEN_GOAL)
    assert station.port.writes[-4:] == [_OPEN, _GRIP, _DISABLE, _OPEN]


@pytest.mark.parametrize("angle", [4.09, 100.01])
def test_angle_outside_calibration_is_not_a_trigger(station, angle):
    pair = station.connect()
    _until(pair, lambda s: pair.ready)
    station.msg.value = angle
    with pytest.raises(RuntimeError, match="标定范围"):
        pair.step()
    assert _GRIP not in station.port.writes
