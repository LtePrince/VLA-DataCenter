"""回 HOME 前只复位左夹爪。串口、右爪 SDK 与时钟均由内存夹具提供。"""

from threading import Event
from unittest.mock import Mock

import pytest
from test_gripper_2080 import _DISABLE, _ENABLE, _READ_ENABLE, _READ_STATE
from test_gripper_2080 import opening_station as opening_station
from test_gripper_auto_open import (
    _OPEN,
    _SLOW,
    _finish_opening,
    _position,
    _take_over,
    _tick,
)
from test_gripper_shadow import rig as rig

from vla_datacenter.drivers.gripper import st3215


def _finish_reset(station, pair, actual):
    link = station.link
    # 每个双臂周期只追上 4 格，检查新目标按实测推进，不能累加旧目标。
    for _ in range(500):
        previous = link.commands[-1]
        count = len(link.commands)
        station.clock.sleep(0.02)
        assert pair.home_reset_step() is False
        assert link.reg[40] and not pair.ready
        if len(link.commands) != count:
            assert len(link.commands) == count + 1
            assert previous < link.commands[-1] <= min(_OPEN, actual + 8)
            assert link.profiles[-1] == _SLOW
        actual = min(actual + 4, link.commands[-1])
        _position(station, actual)
        link.reg[66] = int(actual < link.commands[-1])
        if actual == _OPEN:
            break
    assert actual == link.commands[-1] == _OPEN
    # 第一次到位反馈还不能卸力。确认后才允许双臂开始运动。
    offset = len(link.requests)
    for frame in range(6):
        station.clock.sleep(0.02)
        if pair.home_reset_step():
            assert frame >= 1
            break
        assert link.reg[40]
    else:
        pytest.fail("全开且静止后未完成夹爪复位")
    packets = link.packets[offset:]
    assert packets[: packets.index(_DISABLE)].count(_READ_STATE) >= 2
    assert packets[-3:] == [_DISABLE, _READ_ENABLE, _READ_ENABLE]
    assert not link.closed and not link.reg[40] and not pair.ready
    with pytest.raises(RuntimeError, match="暂停"):
        pair.step()
    station.robot.move_gripper_deg.assert_not_called()


def test_independent_home_observes_then_opens_and_releases(opening_station):
    station = opening_station
    _position(station, 2262)
    pair = station.make()
    pair.open()
    pair.begin_home_reset(lambda: False)
    with pytest.raises(RuntimeError, match="暂停"):
        pair.step()
    for _ in range(250):
        assert pair.home_reset_step() is False
        station.clock.sleep(0.02)
    assert set(station.link.packets) == {_READ_STATE}
    station.robot.move_gripper_deg.assert_not_called()
    for _ in range(5):
        assert pair.home_reset_step() is False
        if station.link.commands:
            break
        station.clock.sleep(0.02)
    assert station.link.commands == [2262] and station.link.profiles == [_SLOW]
    _finish_reset(station, pair, 2262)
    pair.close()
    assert station.link.closed and station.link.writes.count(_DISABLE) == 1


def _released_master(station):
    pair = _take_over(station, _OPEN)
    _finish_opening(station, pair)
    station.robot.msg.value = 54
    assert _tick(station, pair) == 2667
    _position(station, 2667)
    # 右手刚松开，左爪尚未跟回全开。
    station.robot.msg.value = 56.49
    station.clock.sleep(0.02)
    station.robot.move_gripper_deg.reset_mock()
    return pair


def test_shadow_home_reuses_enabled_gripper_and_resumes(opening_station, monkeypatch):
    station = opening_station
    link = station.link
    serial = Mock(return_value=link)
    monkeypatch.setattr(st3215, "_serial", serial)
    pair = _released_master(station)
    pair.begin_home_reset(lambda: False)
    _finish_reset(station, pair, 2667)
    assert link.commands[:2] == [_OPEN, 2667]
    assert 2667 < link.commands[2] <= 2675
    assert link.profiles[2:] == [_SLOW] * (len(link.commands) - 2)
    assert _ENABLE not in link.writes and link.writes.count(_DISABLE) == 1
    station.clock.sleep(8)
    pair.resume_after_home()
    assert pair.step()["command_count"] is None
    assert not pair.ready and not link.reg[40]
    station.robot.move_gripper_deg.assert_not_called()
    serial.assert_called_once()
    assert station.robot.registrations == 1
    pair.close()
    assert link.closed and link.writes.count(_DISABLE) == 1


@pytest.mark.parametrize(
    ("fault", "reason"),
    [
        ("load", "空载"),
        ("squeezed", "松开右夹爪"),
        ("cancel", "取消"),
        ("lock", "失锁"),
    ],
)
def test_home_rejected_before_opening(opening_station, fault, reason):
    station = opening_station
    pair = _released_master(station)
    if fault == "load":
        station.link.set_word(60, 80)
    elif fault == "squeezed":
        station.robot.msg.value = 54
    elif fault == "lock":
        station.robot.locked = False
    with pytest.raises(RuntimeError, match=reason):
        pair.begin_home_reset(lambda: fault == "cancel")
        for _ in range(5):
            station.clock.sleep(0.02)
            pair.home_reset_step()
    pair.close()
    assert station.link.commands == [_OPEN, 2667]
    assert not station.link.reg[40] and station.link.writes.count(_DISABLE) == 1
    station.robot.move_gripper_deg.assert_not_called()


def test_cancel_while_resetting_cannot_send_another_target(opening_station):
    station = opening_station
    pair = _released_master(station)
    stop = Event()
    pair.begin_home_reset(stop.is_set)
    for _ in range(5):
        station.clock.sleep(0.02)
        assert pair.home_reset_step() is False
        if len(station.link.commands) > 2:
            break
    assert len(station.link.commands) == 3
    _position(station, station.link.commands[-1])
    stop.set()
    station.clock.sleep(0.02)
    with pytest.raises(RuntimeError, match="取消"):
        pair.home_reset_step()
    pair.close()
    assert len(station.link.commands) == 3
    assert not station.link.reg[40] and station.link.writes.count(_DISABLE) == 1
    station.robot.move_gripper_deg.assert_not_called()


def test_home_never_completes_with_unconfirmed_release(opening_station):
    station = opening_station
    pair = _take_over(station, _OPEN)
    _finish_opening(station, pair)
    station.robot.move_gripper_deg.reset_mock()
    station.link.failure = "stuck_on"
    pair.begin_home_reset(lambda: False)
    with pytest.raises(RuntimeError, match="无法确认左夹爪已卸力"):
        for _ in range(6):
            station.clock.sleep(0.02)
            assert pair.home_reset_step() is False
    assert not pair.ready and station.link.closed and station.link.reg[40]
    assert station.link.commands == [_OPEN]
    station.robot.move_gripper_deg.assert_not_called()
