"""在内存串口上回放 2080 端点的微小开合和反馈误差。"""

import pytest
from test_gripper_2080 import _check_release
from test_gripper_2080 import opening_station as opening_station
from test_gripper_auto_open import _finish_opening, _position, _take_over, _tick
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


@pytest.mark.parametrize("actual", [1928, 1929, 1930])
def test_closed_position_tolerance_does_not_change_command_limit(tracking, actual):
    station, pair = tracking
    _reach(station, pair, 19.5, _MIN)
    station.link.set_word(56, actual)
    assert _tick(station, pair) is None
    assert pair.ready and min(station.link.commands) == _MIN
    _reach(station, pair, 56.438, _MAX)
    assert station.link.commands[-1] == _MAX


def test_closed_position_beyond_tolerance_releases(tracking):
    station, pair = tracking
    _reach(station, pair, 19.5, _MIN)
    station.link.set_word(56, 1927)
    with pytest.raises(RuntimeError, match="范围.*1927"):
        _tick(station, pair)
    assert not pair.ready and station.link.closed
    assert min(station.link.commands) == _MIN
