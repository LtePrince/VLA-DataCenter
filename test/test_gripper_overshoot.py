"""回放快速闭合转夹持时，左爪沿闭合方向越过上一条位置指令。"""

import pytest
from test_gripper_2080 import opening_station as opening_station
from test_gripper_auto_open import _SLOW, _position
from test_gripper_cadence import _step
from test_gripper_endpoints import tracking as tracking
from test_gripper_shadow import rig as rig
from test_gripper_torque import _limit


def _approach(tracking, goal, speed, load, angle):
    station, pair = tracking
    station.robot.msg.value = 25
    for _ in range(40):
        command = _step(station, pair, 40)["command_count"]
        if command == goal + 3:
            break
        if command is not None:
            _position(station, max(command + 2, goal + 35))
    else:
        pytest.fail("未到达回放前的快速闭合目标")
    station.robot.msg.value = angle
    station.link.set_word(60, load)
    station.link.set_word(58, 0x8000 | speed)
    station.link.reg[66] = 1


@pytest.mark.parametrize(
    "goal,speed,load,angle,offsets",
    [
        (2247, 300, 40, 16.561, [10, 6, 2, -2, -6, -11, -16, -21, -26, -31]),
        (1986, 200, 68, 17.034, [10, 6, 2, -2, -8, -12, -16, -19, -23, -27]),
    ],
)
def test_deep_close_passes_old_goal_at_low_speed(
    tracking, goal, speed, load, angle, offsets
):
    station, pair = tracking
    _approach(tracking, goal, speed, load, angle)
    samples = []
    for i, offset in enumerate(offsets):
        _position(station, goal + offset)
        samples.append(_step(station, pair, 40 if i == 0 else 20.1))
    for i, sample in enumerate(samples):
        command = sample["command_count"]
        if i == 0:
            assert command == goal
        elif i < 4 or i % 2:
            assert command is None
        else:
            assert command == sample["follower_count"] - 3
            assert sample["follower_torque_limit"] == 200
    assert station.link.profiles[-4:] == [_SLOW] * 4
    assert pair.ready and station.link.reg[40]


def _cross_goal(tracking, last_offset=-2):
    station, pair = tracking
    _approach(tracking, 2247, 300, 40, 16.561)
    for i, offset in enumerate([10, 6, 2, last_offset]):
        _position(station, 2247 + offset)
        _step(station, pair, 40 if i == 0 else 20.1)
    assert station.link.commands[-1] == 2247 and _limit(station.link) == 200


@pytest.mark.parametrize(
    "condition",
    ["opening", "stopped", "reverse", "lost", "saturated", "shallow", "stale"],
)
def test_overshoot_requires_loaded_inward_motion_and_fresh_deep_grip(
    tracking, condition
):
    station, pair = tracking
    _cross_goal(tracking)
    link = station.link
    if condition == "opening":
        link.set_word(58, 1)
    elif condition == "stopped":
        link.set_word(58, 0)
    elif condition == "reverse":
        link.set_word(60, 0x400 | 40)
    elif condition == "lost":
        link.set_word(60, 0)
    elif condition == "saturated":
        link.set_word(60, 200)
    elif condition == "shallow":
        station.robot.msg.value = 19.51
    elif condition == "stale":
        station.robot.delay = 0.04
    _position(station, 2241)
    interval = 40 if condition == "stale" else 20.1
    assert _step(station, pair, interval)["command_count"] is None
    assert link.commands[-1] == 2247 and _limit(link) == 200


def test_negative_speed_cannot_replace_actual_progress(tracking):
    station, pair = tracking
    _cross_goal(tracking, last_offset=-6)
    # 速度仍报负值，但实测没有再向内走，不能追位或延长 100 ms。
    for _ in range(4):
        assert _step(station, pair, 20.1)["command_count"] is None
    with pytest.raises(RuntimeError, match="未跟上"):
        _step(station, pair, 20.1)
    assert station.link.commands[-1] == 2247 and not station.link.reg[40]


def test_excess_overshoot_still_stops(tracking):
    station, pair = tracking
    _cross_goal(tracking)
    _position(station, 2247 - 39)
    with pytest.raises(RuntimeError, match="跟踪偏差过大"):
        _step(station, pair, 20.1)
    assert station.link.commands[-1] == 2247 and not station.link.reg[40]


def test_overshoot_cannot_enter_pressure_range(tracking):
    station, pair = tracking
    _approach(tracking, 1986, 200, 68, 17.034)
    for i, actual in enumerate([1996, 1992, 1988, 1984, 1978]):
        _position(station, actual)
        _step(station, pair, 40 if i == 0 else 20.1)
    for actual in [1974, 1966, 1957, 1948, 1940, 1933]:
        _position(station, actual)
        assert _step(station, pair, 40)["command_count"] == max(1931, actual - 3)
        assert station.link.profiles[-1] == _SLOW
    _position(station, 1930)
    assert _step(station, pair, 40)["command_count"] is None
    assert min(station.link.commands) == 1931


def test_releasing_after_overshoot_still_opens_on_confirmed_input(tracking):
    station, pair = tracking
    _cross_goal(tracking)
    _position(station, 2241)
    assert _step(station, pair, 20.1)["command_count"] == 2238
    station.robot.msg.value = 56.438
    _position(station, 2235)
    assert _step(station, pair, 40)["command_count"] is None
    assert _step(station, pair, 40)["command_count"] == 2235 + 32
    assert _limit(station.link) == 200
