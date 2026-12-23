"""使用 2080 完整配置、内存串口和模拟 SDK 回放左爪启动张开。"""

from unittest.mock import Mock, call

import pytest
from test_gripper_2080 import _DISABLE, _check_release, _settle
from test_gripper_2080 import opening_station as opening_station
from test_gripper_shadow import rig as rig

from vla_datacenter.configs.gripper import gripper_status

_OPEN = 2699
_SLOW = (5, 0, 100)
_SPRING = call(63.985, force=0.3)


def _position(station, count):
    station.link.set_word(56, count)
    station.link.set_word(67, count)


def _take_over(station, start=2262):
    _position(station, start)
    pair = _settle(station)
    snapshot = pair.step()
    assert gripper_status()["gripper_open_on_start"]
    assert snapshot["follower_enabled"] and not pair.ready
    assert snapshot["follower_count"] == snapshot["follower_goal"] == start
    assert snapshot["command_count"] is None
    assert station.link.commands == [start] and station.link.profiles == [_SLOW]
    station.robot.move_gripper_deg.assert_called_once_with(63.985, force=0.3)
    return pair


def _tick(station, pair):
    station.clock.sleep(0.04)
    return pair.step()["command_count"]


def _finish_opening(station, pair):
    # 模拟每轮只前进 4 格。检查新目标始终基于实测，不能累积未到达的步长。
    link = station.link
    actual = link.commands[-1]
    while actual < _OPEN:
        last = link.commands[-1]
        goal = _tick(station, pair)
        assert not pair.ready
        if goal is not None:
            assert last < goal <= min(actual + 8, _OPEN)
            assert link.commands[-1] == goal and link.profiles[-1] == _SLOW
        assert link.commands[-1] > actual
        actual = min(actual + 4, link.commands[-1])
        _position(station, actual)
        link.reg[66] = int(actual < link.commands[-1])
    assert _tick(station, pair) is None and not pair.ready
    assert _tick(station, pair) is None and pair.ready
    assert link.commands[-1] == _OPEN


@pytest.mark.parametrize("start", [1931, 1943, 1944, 2262, 2698, _OPEN])
def test_start_opens_from_any_valid_width_then_follows(opening_station, start):
    station = opening_station
    pair = _take_over(station, start)
    _finish_opening(station, pair)
    link = station.link
    assert all(a < b for a, b in zip(link.commands, link.commands[1:]))
    assert link.profiles == [_SLOW] * len(link.commands)
    # 松手休止区保持全开，轻捏后按新映射跟随，松手恢复全开。
    for angle, expected in [
        (55.49, None),
        (55, 2688),
        (54, 2664),
        (55, 2688),
        (56.49, _OPEN),
    ]:
        station.robot.msg.value = angle
        assert _tick(station, pair) == expected
        _position(station, link.commands[-1])
    assert link.profiles[-4:] == [(100, 0, 3000)] * 4
    spring = station.robot.move_gripper_deg
    assert spring.call_args_list == [_SPRING] * spring.call_count
    pair.close()
    _check_release(link)


@pytest.mark.parametrize(
    ("register", "value", "reason"),
    [
        (56, 1930, "范围"),
        (56, 2700, "范围"),
        (42, 1779, "目标.*范围"),
        (42, 2700, "目标.*范围"),
        (60, 1, "空载"),
        (58, 1, "静止"),
        (67, 2261, "原位目标"),
        (69, 5, "空载"),
    ],
)
def test_opening_still_requires_safe_takeover(opening_station, register, value, reason):
    station = opening_station
    _position(station, 2262)
    station.link.set_word(register, value)
    with pytest.raises(RuntimeError, match=reason):
        station.make().open()
    assert station.link.closed and not station.link.writes
    station.robot.move_gripper_deg.assert_not_called()


@pytest.mark.parametrize("actual", [2700, 2701, 2702])
def test_open_accepts_small_measured_overshoot_after_enable(opening_station, actual):
    station = opening_station
    pair = _take_over(station, _OPEN - 4)
    assert _tick(station, pair) == _OPEN
    # RAM 42 保持 2699，只有实测位置稍微越过目标。
    _position(station, _OPEN)
    station.link.set_word(56, actual)
    assert _tick(station, pair) is None and not pair.ready
    assert _tick(station, pair) is None and pair.ready
    assert _tick(station, pair) is None
    assert station.link.commands == [_OPEN - 4, _OPEN]
    pair.close()
    _check_release(station.link)


def test_open_rejects_feedback_four_counts_past_limit(opening_station):
    station = opening_station
    pair = _take_over(station, _OPEN)
    station.link.set_word(56, 2703)
    with pytest.raises(RuntimeError, match="范围.*2703"):
        _tick(station, pair)
    assert not pair.ready and station.link.commands == [_OPEN]
    _check_release(station.link)


@pytest.mark.parametrize("angle", [9.4, 54, 57.5])
def test_mismatch_keeps_shadow_starting_until_master_released(opening_station, angle):
    station = opening_station
    _position(station, _OPEN)
    station.robot.msg.value = angle
    pair = _settle(station)
    for _ in range(10):
        sample = pair.step()
        assert not pair.ready and sample["follower_phase"] == "opening"
        assert not station.link.writes
        station.clock.sleep(0.04)
    station.robot.move_gripper_deg.assert_not_called()
    station.robot.msg.value = 56.442
    assert _tick(station, pair) is None and not pair.ready
    assert station.link.commands == [_OPEN]
    _finish_opening(station, pair)
    pair.close()
    _check_release(station.link)


def test_right_grip_during_opening_pauses_without_reversing_or_aborting(
    opening_station,
):
    station = opening_station
    pair = _take_over(station, 2083)
    for _ in range(5):
        _tick(station, pair)
        _position(station, station.link.commands[-1])
    before = station.link.commands.copy()
    station.robot.msg.value = 55.40
    for _ in range(315):
        assert _tick(station, pair) is None and not pair.ready
    assert station.link.commands == before
    station.robot.msg.value = 56.442
    _finish_opening(station, pair)
    pair.close()
    _check_release(station.link)


@pytest.mark.parametrize("wait_ms", [20, 40])
def test_full_open_and_two_matching_feedback_frames_required(opening_station, wait_ms):
    station = opening_station
    pair = _take_over(station, _OPEN)
    assert _tick(station, pair) is None and not pair.ready
    station.robot.msg.value = 45
    station.clock.sleep(wait_ms / 1000)
    sample = pair.step()
    assert sample["follower_count"] == _OPEN
    assert not pair.ready and sample["follower_phase"] == "opening"
    station.robot.msg.value = 56.442
    _finish_opening(station, pair)
    assert station.link.commands == [_OPEN]
    pair.close()
    _check_release(station.link)


def test_can_stop_while_waiting_for_master_without_engaging_left(opening_station):
    station = opening_station
    pair = _settle(station)
    station.robot.msg.value = 35
    assert not pair.step()["follower_enabled"] and not pair.ready
    pair.close()
    assert station.link.closed and not station.link.writes
    station.robot.move_gripper_deg.assert_not_called()


@pytest.mark.parametrize("interruption", ["cached", "moving", "speed", "feedback_goal"])
def test_open_needs_two_consecutive_fresh_static_frames(opening_station, interruption):
    station = opening_station
    pair = _take_over(station, _OPEN)
    assert _tick(station, pair) is None and not pair.ready
    read = station.robot.get_gripper_status
    if interruption == "cached":
        station.robot.get_gripper_status = Mock(return_value=read())
    elif interruption == "moving":
        station.link.reg[66] = 1
    elif interruption == "speed":
        station.link.set_word(58, 1)
    else:
        station.link.set_word(67, _OPEN - 4)
    assert _tick(station, pair) is None and not pair.ready
    station.robot.get_gripper_status = read
    station.link.reg[66] = 0
    station.link.set_word(58, 0)
    _position(station, _OPEN)
    _finish_opening(station, pair)
    assert station.link.commands == [_OPEN]
    pair.close()
    _check_release(station.link)


def test_cached_feedback_cannot_advance_opening_or_repeat_spring(opening_station):
    station = opening_station
    pair = _take_over(station)
    read = station.robot.get_gripper_status
    station.robot.get_gripper_status = Mock(return_value=read())
    for _ in range(2):
        assert _tick(station, pair) is None and not pair.ready
    assert station.link.commands == [2262]
    station.robot.move_gripper_deg.assert_called_once()
    with pytest.raises(RuntimeError, match="反馈过期"):
        _tick(station, pair)
    _check_release(station.link)


@pytest.mark.parametrize(
    ("fault", "reason"),
    [
        ("lock", "失锁"),
        ("missing", "反馈缺失"),
        ("load", "限矩"),
        ("backward", "方向"),
        ("goal", "改写"),
        ("speed", "运动参数"),
        ("period", "控制周期超时"),
    ],
)
def test_fault_during_opening_stops_and_releases(opening_station, fault, reason):
    station = opening_station
    pair = _take_over(station)
    assert _tick(station, pair) == 2270
    if fault == "lock":
        station.robot.locked = False
    elif fault == "missing":
        station.robot.get_gripper_status = Mock(return_value=None)
    elif fault == "load":
        station.link.set_word(60, 200)
    elif fault == "backward":
        _position(station, 2258)
    elif fault == "goal":
        station.link.set_word(42, 2269)
    elif fault == "speed":
        station.link.set_word(46, 3000)
    elif fault == "period":
        station.clock.sleep(0.07)
    with pytest.raises(RuntimeError, match=reason):
        _tick(station, pair)
    assert not pair.ready and station.link.commands == [2262, 2270]
    assert station.robot.move_gripper_deg.call_count == 2
    _check_release(station.link)


def test_startup_stall_cannot_queue_more_commands(opening_station):
    station = opening_station
    pair = _take_over(station)
    assert _tick(station, pair) == 2270
    for _ in range(2):
        assert _tick(station, pair) is None
    with pytest.raises(RuntimeError, match="未跟上"):
        _tick(station, pair)
    assert station.link.commands == [2262, 2270]
    _check_release(station.link)


def test_opening_has_deadline_even_if_target_reached_but_moving(opening_station):
    station = opening_station
    pair = _take_over(station, _OPEN)
    station.link.reg[66] = 1
    for _ in range(299):
        assert _tick(station, pair) is None and not pair.ready
    with pytest.raises(RuntimeError, match="启动张开超时"):
        for _ in range(2):
            _tick(station, pair)
    assert station.link.commands == [_OPEN]
    _check_release(station.link)


def test_manual_stop_during_opening_releases_once(opening_station):
    station = opening_station
    pair = _take_over(station)
    assert _tick(station, pair) == 2270
    with pytest.raises(RuntimeError, match="未就绪"):
        pair.pause_for_home()
    pair.close()
    pair.close()
    assert not pair.ready and station.link.commands == [2262, 2270]
    _check_release(station.link)


def test_home_releases_without_waiting_for_follower_to_open(opening_station):
    station = opening_station
    pair = _take_over(station, _OPEN)
    _finish_opening(station, pair)
    station.robot.msg.value = 54
    assert _tick(station, pair) == 2667
    _position(station, 2667)
    station.robot.msg.value = 56.49
    station.clock.sleep(0.04)
    pair.pause_for_home()
    assert not station.link.reg[40]
    pair.close()
    assert station.link.commands == [_OPEN, 2667]
    _check_release(station.link)


def test_home_resumes_with_new_hold_and_opening(opening_station):
    station = opening_station
    pair = _take_over(station, _OPEN)
    _finish_opening(station, pair)
    pair.pause_for_home()
    link = station.link
    assert not pair.ready and not link.reg[40] and not link.closed
    station.clock.sleep(8)
    _position(station, 2262)
    pair.resume_after_home()
    for _ in range(125):
        assert pair.step()["command_count"] is None and not pair.ready
        station.clock.sleep(0.04)
    assert link.commands == [_OPEN] and not link.reg[40]
    station.clock.sleep(0.01)
    assert pair.step()["follower_enabled"] and not pair.ready
    assert link.commands == [_OPEN, 2262]
    _finish_opening(station, pair)
    pair.close()
    assert station.robot.registrations == 1
    assert link.closed and not link.reg[40] and link.writes.count(_DISABLE) == 2


@pytest.mark.parametrize("direction", [-1, 1])
def test_slow_unloaded_drift_uses_latest_position_at_shadow_start(
    opening_station, direction
):
    station = opening_station
    _position(station, 2015)
    pair = station.make()
    pair.open()
    for i in range(125):
        _position(station, 2015 + direction * (i // 10))
        assert not pair.step()["follower_enabled"]
        station.clock.sleep(0.04)
    assert not station.link.writes
    actual = 2015 + direction * 12
    station.clock.sleep(0.01)
    assert pair.step()["follower_enabled"]
    assert station.link.commands == [actual]
    assert _tick(station, pair) == actual + 8
    pair.close()


def test_fast_unloaded_drift_fails_with_measured_change(opening_station):
    station = opening_station
    _position(station, 2015)
    pair = station.make()
    pair.open()
    for delta in (1, 2, 3):
        station.clock.sleep(0.04)
        _position(station, 2015 + delta)
        pair.step()
    station.clock.sleep(0.04)
    _position(station, 2019)
    with pytest.raises(RuntimeError, match="200 ms 变化 4 格") as error:
        pair.step()
    assert any("接管故障帧" in note for note in error.value.__notes__)
    assert station.link.closed and not station.link.writes
