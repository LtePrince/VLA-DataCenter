"""仅用内存串口与模拟时钟回放双臂到 HOME 后的左爪张开。"""

import json
from unittest.mock import Mock

import pytest
from test_gripper_2080 import _DISABLE, _ENABLE, _READ_ENABLE, _READ_STATE
from test_gripper_2080 import opening_station as opening_station
from test_gripper_auto_open import _OPEN, _SLOW, _position
from test_gripper_shadow import rig as rig

from vla_datacenter.configs.gripper import load_gripper_config
from vla_datacenter.drivers.gripper import ST3215Gripper
from vla_datacenter.runtime import home_gripper
from vla_datacenter.runtime.home_gripper import HomeGripper, open_home_release

_RELEASE = [_DISABLE, _READ_ENABLE, _READ_ENABLE]


@pytest.fixture
def station(opening_station, monkeypatch):
    station = opening_station
    station.path.write_text(json.dumps(station.config))
    station.path.chmod(0o600)
    monkeypatch.setattr(home_gripper, "time", station.clock)
    station.robot.get_gripper_status = Mock(side_effect=AssertionError("禁止读右爪"))
    yield station
    assert not station.robot.registrations
    station.robot.move_gripper_deg.assert_not_called()


@pytest.fixture
def released(station):
    station.link.reg[40] = 1
    with open_home_release(station.robot.check) as gripper:
        assert gripper.config == load_gripper_config()
        assert station.link.packets == _RELEASE and not station.link.reg[40]
        yield gripper
    assert station.link.closed


def _tick(station, gripper, dt=0.02):
    station.clock.sleep(dt)
    return gripper.step(station.robot.check)


def _take_over(station, gripper, actual=2262):
    _position(station, actual)
    for _ in range(10):
        assert _tick(station, gripper) is False
        assert station.link.writes == [_DISABLE]
    for _ in range(3):
        assert _tick(station, gripper) is False
        if station.link.commands:
            break
    assert station.link.commands == [actual] and station.link.reg[40]


@pytest.mark.parametrize(
    "start,old_goal",
    [
        (1933, 1780),
        (2181, 1780),
        (2262, 1930),
        (2262, 2279),
        (2698, 2279),
        (2699, 1780),
    ],
)
def test_only_open_after_home_and_confirm_release(station, released, start, old_goal):
    link = station.link
    link.set_word(42, old_goal)
    link.reg[63] = 33
    # 回位途中被动漂移。直到上层调用 step 才能采样、观察和接管。
    station.clock.sleep(15)
    assert link.packets == _RELEASE
    _take_over(station, released, start)
    actual = start
    last_write = station.clock.time()
    for _ in range(450):
        if actual == _OPEN:
            break
        previous = len(link.commands)
        assert _tick(station, released) is False
        if len(link.commands) != previous:
            assert len(link.commands) == previous + 1
            assert station.clock.time() - last_write >= 0.035
            assert link.commands[-2] < link.commands[-1] <= min(_OPEN, actual + 8)
            last_write = station.clock.time()
        actual = min(link.commands[-1], actual + 2)
        _position(station, actual)
        link.reg[66] = int(actual < link.commands[-1])
    assert actual == _OPEN
    assert link.profiles == [_SLOW] * len(link.commands)
    assert _ENABLE not in link.writes and old_goal not in link.commands
    before = len(link.requests)
    assert _tick(station, released) is False and link.reg[40]
    for _ in range(5):
        if _tick(station, released):
            break
    else:
        pytest.fail("全开后未确认卸力")
    assert link.packets[before:-3].count(_READ_STATE) >= 2
    assert link.packets[-3:] == _RELEASE and not link.reg[40]
    assert not link.closed
    count = len(link.requests)
    assert _tick(station, released) and len(link.requests) == count


def test_still_window_uses_latest_position(station, released):
    for i in range(12):
        _position(station, 2262 + min(3, i // 3))
        _tick(station, released)
    assert station.link.commands == [2265]


@pytest.mark.parametrize(
    "register,value,reason",
    [
        (40, 1, "已使能"),
        (60, 1, "空载"),
        (69, 5, "空载"),
        (58, 1, "未静止"),
        (66, 1, "未静止"),
        (67, 2277, "原位目标"),
        (62, 116, "电压"),
        (63, 42, "温度"),
        (31, 1, "偏移"),
        (48, 250, "限矩"),
        (9, 1922, "限位"),
        (56, 1930, "范围"),
        (42, 1779, "目标"),
    ],
)
def test_unsafe_takeover_never_writes_position(
    station, released, register, value, reason
):
    if register in (40, 62, 63, 66):
        station.link.reg[register] = value
    else:
        station.link.set_word(register, value)
    with pytest.raises(RuntimeError, match=f"已到 HOME.*{reason}"):
        _tick(station, released)
    assert station.link.writes == [_DISABLE]


@pytest.mark.parametrize(
    "register,value,reason",
    [
        (9, 1800, "目标"),
        (40, 1, "已使能"),
        (60, 1, "空载"),
        (67, 2180, "原位目标"),
        (58, 1, "未静止"),
        (42, 1781, "目标被改写"),
    ],
)
def test_residual_pressure_does_not_bypass_takeover_checks(
    station, released, register, value, reason
):
    link = station.link
    _position(station, 2181)
    link.set_word(42, 1780)
    assert not _tick(station, released)
    if register == 40:
        link.reg[40] = value
    else:
        link.set_word(register, value)
    with pytest.raises(RuntimeError, match=reason):
        _tick(station, released)
    assert link.writes == [_DISABLE] and not link.commands


def test_shadow_previous_goal_checked_before_takeover(station):
    config = load_gripper_config()
    follower = ST3215Gripper(
        config.port, config.servo_id, station.robot.check, follow=True, managed=True
    )
    follower.open()
    try:
        gripper = HomeGripper(follower, config, previous_goal=2278)
        with pytest.raises(RuntimeError, match="目标被改写"):
            _tick(station, gripper)
        assert not station.link.writes and not station.link.closed
    finally:
        follower.close()


@pytest.mark.parametrize("fault", ["drift", "goal"])
def test_changes_during_still_window_block_takeover(station, released, fault):
    _tick(station, released)
    if fault == "drift":
        _position(station, 2282)
    else:
        station.link.set_word(42, 2278)
    with pytest.raises(RuntimeError, match="未静止|目标被改写"):
        _tick(station, released)
    assert station.link.writes == [_DISABLE]


@pytest.mark.parametrize("fault", ["disable", "ignore", "lost"])
def test_uncertain_hold_always_releases_without_retry(station, released, fault):
    link = station.link
    if fault == "disable":
        link.auto_enable = False
    elif fault == "ignore":
        link.failure = "goal_ignored"
    else:
        link.after_position = lambda: setattr(station.robot, "locked", False)
    with pytest.raises(RuntimeError, match="未确认使能|原位接管|失锁"):
        _take_over(station, released)
    assert link.commands == [2262] and _ENABLE not in link.writes
    assert link.packets[-3:] == _RELEASE and not link.reg[40]


@pytest.mark.parametrize(
    "fault,reason",
    [
        ("locked", "失锁"),
        ("temperature", "温度"),
        ("load", "限矩"),
        ("delay", "采样间隔"),
        ("stale", "读数过期"),
        ("goal", "目标被改写"),
        ("backward", "方向"),
        ("stall", "受阻"),
    ],
)
def test_fault_while_opening_disables_and_stops(station, released, fault, reason):
    _take_over(station, released)
    link = station.link
    assert _tick(station, released, 0.04) is False
    assert link.commands == [2262, 2270]
    if fault == "locked":
        station.robot.locked = False
    elif fault == "temperature":
        link.reg[63] = 55
    elif fault == "load":
        link.set_word(60, 200)
    elif fault == "delay":
        station.clock.sleep(0.09)
    elif fault == "stale":
        link.on_read = lambda: station.clock.sleep(0.036)
    elif fault == "goal":
        link.set_word(42, 2269)
    elif fault == "backward":
        _position(station, 2258)
    with pytest.raises(RuntimeError, match=reason):
        for _ in range(6):
            _tick(station, released)
    assert link.packets[-3:] == _RELEASE and not link.reg[40]
    with pytest.raises(RuntimeError, match="禁止自动重试"):
        _tick(station, released)
    assert link.commands == [2262, 2270] and not link.closed


def test_moving_at_target_resets_confirmation_and_times_out(station, released):
    _take_over(station, released, _OPEN)
    assert not _tick(station, released, 0.04)
    station.link.reg[66] = 1
    assert not _tick(station, released)
    station.link.reg[66] = 0
    assert not _tick(station, released)
    station.link.reg[66] = 1
    with pytest.raises(RuntimeError, match="张开超时"):
        for _ in range(600):
            assert not _tick(station, released)
    assert station.link.packets[-3:] == _RELEASE and not station.link.reg[40]


def test_unconfirmed_release_never_reports_completion(station, released):
    _take_over(station, released, _OPEN)
    station.link.failure = "stuck_on"
    assert not _tick(station, released, 0.04)
    with pytest.raises(RuntimeError, match="无法确认左夹爪已卸力"):
        _tick(station, released, 0.04)
    assert station.link.reg[40] and station.link.commands == [_OPEN]
