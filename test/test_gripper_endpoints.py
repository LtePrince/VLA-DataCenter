"""在内存串口上回放 2080 端点的微小开合和反馈误差。"""

import pytest
from test_gripper_2080 import _check_release
from test_gripper_2080 import opening_station as opening_station
from test_gripper_auto_open import _finish_opening, _position, _take_over, _tick
from test_gripper_cadence import _step
from test_gripper_shadow import rig as rig

_MIN, _NORMAL, _MAX = 1931, 1944, 2699


@pytest.fixture
def tracking(opening_station):
    station = opening_station
    pair = _take_over(station, _MAX)
    _finish_opening(station, pair)
    try:
        yield station, pair
    finally:
        pair.close()
        _check_release(station.link)


def _reach(station, pair, angle, target):
    """使用理想位置回读，允许主端大变化所需的额外确认帧。"""
    station.robot.msg.value = angle
    for _ in range(50):
        goal = _tick(station, pair)
        if goal is not None:
            assert _MIN <= goal <= _MAX
            _position(station, goal)
            if goal == target:
                return
    pytest.fail(f"未到达目标 {target}，最近指令 {station.link.commands[-5:]}")


@pytest.mark.parametrize(("angle", "near"), [(55.40, 2697), (55.42, 2698)])
def test_release_reaches_full_open_across_deadband(tracking, angle, near):
    station, pair = tracking
    _reach(station, pair, 55, 2688)
    _reach(station, pair, angle, near)
    station.robot.msg.value = 56.438
    assert _tick(station, pair) == _MAX
    _position(station, _MAX)
    assert _tick(station, pair) is None
    assert station.link.commands[-2:] == [near, _MAX]


@pytest.mark.parametrize(("angle", "near"), [(24.33, 1945), (24.36, 1946)])
def test_close_reaches_normal_limit_across_deadband(tracking, angle, near):
    station, pair = tracking
    _reach(station, pair, angle, near)
    station.robot.msg.value = 24.26
    assert _tick(station, pair) == _NORMAL
    _position(station, _NORMAL)
    assert _tick(station, pair) is None
    assert station.link.commands[-2:] == [near, _NORMAL]


@pytest.mark.parametrize(("angle", "near"), [(19.75, 1932), (20, 1933)])
def test_last_squeeze_counts_are_sent_once_at_low_speed(tracking, angle, near):
    station, pair = tracking
    _reach(station, pair, 24.26, _NORMAL)
    _reach(station, pair, angle, near)
    station.robot.msg.value = 19.5
    assert _tick(station, pair) == _MIN
    _position(station, _MIN)
    assert _tick(station, pair) is None
    assert station.link.commands[-2:] == [near, _MIN]
    assert station.link.profiles[-1] == (5, 0, 100)


@pytest.mark.parametrize("actual", [1920, 1927, 1928, 1929, 1930])
def test_closed_position_tolerance_does_not_change_command_limit(tracking, actual):
    station, pair = tracking
    _reach(station, pair, 19.5, _MIN)
    station.link.set_word(56, actual)
    sample = _step(station, pair, 40)
    assert sample["command_count"] is None and sample["follower_count"] == actual
    if actual < 1921:
        assert sample["follower_mm"] == 0
    assert pair.ready and min(station.link.commands) == _MIN
    _reach(station, pair, 56.438, _MAX)
    assert station.link.commands[-1] == _MAX


@pytest.mark.parametrize(
    "goal,previous,actual,speed,previous_load,load,angle",
    [
        (1931, 1929, 1924, 250, 72, 72, 13.421),
        (1931, 1932, 1924, 350, 72, 72, 10.703),
        (1932, 1929, 1926, 150, 48, 48, 14.379),
        (1940, 1930, 1924, 300, 68, 68, 16.494),
        (1931, 1928, 1925, 150, 72, 84, 17.030),
    ],
)
def test_2080_inward_overshoot_then_release(
    tracking, goal, previous, actual, speed, previous_load, load, angle
):
    station, pair = tracking
    _reach(station, pair, {1931: 19.5, 1932: 19.75, 1940: 22.5}[goal], goal)
    station.robot.msg.value = angle
    link = station.link
    link.set_word(58, 0x8000 | speed)
    link.reg[66] = 1
    for position, force in [(previous, previous_load), (actual, load)]:
        link.set_word(60, force)
        _position(station, position)
        sample = _step(station, pair, 20.1)
        assert pair.ready and sample["follower_goal"] == goal
        assert sample["command_count"] is None
        assert sample["follower_torque_limit"] == 200
    assert min(link.commands) == goal
    link.set_word(58, 0)
    link.set_word(60, 0)
    link.reg[66] = 0
    _position(station, goal)
    _reach(station, pair, 56.438, _MAX)
    assert min(link.commands) == goal


def test_lower_feedback_endpoint_still_checks_tracking_error(tracking):
    station, pair = tracking
    _reach(station, pair, 19.5, _MIN)
    _position(station, 1700)
    # 1700 本身未越界，但距已发目标 231 格，必须由独立偏差保护卸力。
    with pytest.raises(RuntimeError, match="跟踪偏差过大.*实测 1700.*偏差 231"):
        _tick(station, pair)
    assert not pair.ready and station.link.closed and min(station.link.commands) == _MIN


def test_overshoot_cannot_lower_opening_goal_or_mask_stall(tracking):
    station, pair = tracking
    _reach(station, pair, 19.5, _MIN)
    station.robot.msg.value = 56.438
    _position(station, _MIN - 35)
    writes = station.link.writes
    for _ in range(5):
        assert _step(station, pair, 20.1)["command_count"] is None
    assert station.link.writes == writes
    with pytest.raises(RuntimeError, match="未跟上"):
        _step(station, pair, 20.1)
    assert not station.link.reg[40] and min(station.link.commands) == _MIN


def test_servo_minimum_still_limits_feedback(tracking):
    station, pair = tracking
    _reach(station, pair, 19.5, _MIN)
    station.link.set_word(9, 1921)
    _position(station, 1920)
    with pytest.raises(RuntimeError, match="实测位置.*1921～2702"):
        _tick(station, pair)
    assert not pair.ready and station.link.closed


def test_legacy_config_keeps_closed_position_tolerance(opening_station):
    station = opening_station
    station.config["squeeze"].pop("pressure_min_count")
    pair = _take_over(station, _MAX)
    _finish_opening(station, pair)
    _reach(station, pair, 19.5, _MIN)
    station.link.set_word(56, 1927)
    with pytest.raises(RuntimeError, match="范围.*1927"):
        _tick(station, pair)
    assert not pair.ready and station.link.closed
    assert min(station.link.commands) == _MIN
