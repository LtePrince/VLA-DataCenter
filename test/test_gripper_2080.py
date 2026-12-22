"""回放 2080 主从夹爪的使能、跟随与卸力，全程使用内存串口。"""

import json
from pathlib import Path
from unittest.mock import Mock, call

import pytest
from test_gripper_shadow import Link
from test_gripper_shadow import rig as rig
from test_st3215_feedback import _REGISTERS

from vla_datacenter.configs.gripper import Calibration, gripper_status
from vla_datacenter.drivers.gripper import st3215

_CONFIG = Path(__file__).resolve().parents[1] / "configs/gripper_2080.json"
_ENABLE = bytes((3, 40, 1))
_DISABLE = bytes((3, 40, 0))
_READ_ENABLE = bytes((2, 40, 1))
_READ_STATE = bytes((2, 3, 68))


class ManagedLink(Link):
    failure = None

    def __init__(self):
        super().__init__()
        self.reg[:] = _REGISTERS

    @property
    def packets(self):
        return [request[4:-1] for request in self.requests]

    @property
    def writes(self):
        return [packet for packet in self.packets if packet[0] == 3]

    def write(self, request):
        if request[5] != 40:
            size = super().write(request)
            if request[4] == 3 and self.failure == "goal_ignored":
                self.set_word(42, 2279)
            return size
        assert request[:3] == b"\xff\xff\x01"
        assert sum(request[2:]) % 256 == 255 and len(request) == request[3] + 4
        self.requests.append(request)
        packet = request[4:-1]
        if packet == _READ_ENABLE:
            data = self.reg[40:41]
        else:
            assert packet in (_ENABLE, _DISABLE)
            if (packet, self.failure) not in (
                (_ENABLE, "ignored"),
                (_DISABLE, "stuck_on"),
            ):
                self.reg[40] = packet[-1]
            data = b""
        body = bytes((1, len(data) + 2, 0)) + data
        self.pending = b"\xff\xff" + body + bytes((~sum(body) & 255,))
        if packet == _ENABLE and self.failure == "no_ack":
            self.pending = b""
        return len(request)


@pytest.fixture
def station(rig, monkeypatch):
    rig.config.clear()
    rig.config.update(json.loads(_CONFIG.read_text()))
    rig.robot.move_gripper_deg = Mock()
    rig.robot.msg.status_code = 0x40
    rig.robot.msg.value = 56.438
    rig.link = ManagedLink()
    monkeypatch.setattr(st3215, "_serial", lambda name: rig.link)
    monkeypatch.setattr(st3215, "time", rig.clock)
    return rig


def _settle(station):
    pair = station.make()
    pair.open()
    for _ in range(125):
        assert pair.step()["command_count"] is None
        assert not pair.ready
        station.clock.sleep(0.04)
    assert set(station.link.packets) == {_READ_STATE}
    station.robot.move_gripper_deg.assert_not_called()
    station.clock.sleep(0.01)
    return pair


def _check_release(link):
    assert link.closed and link.reg[40] == 0
    assert link.packets[-3:] == [_DISABLE, _READ_ENABLE, _READ_ENABLE]
    assert link.writes.count(_DISABLE) == 1


@pytest.mark.parametrize(
    ("goal", "angle", "target"), [(2279, 58, 2281), (2278, 54, 2275), (2060, 54, 2275)]
)
def test_enable_in_place_then_follow(station, goal, angle, target):
    link = station.link
    link.set_word(42, goal)
    assert Calibration(**station.config["calibration"]).target(56.438) == 2274
    pair = _settle(station)
    state = pair.step()
    assert pair.ready and state["follower_enabled"]
    assert state["follower_goal"] == state["follower_count"] == 2278
    assert state["master_status"] == 0x40
    station.robot.move_gripper_deg.assert_called_once_with(63.985, force=0.3)
    assert state["command_count"] is None
    expected = [2278] if goal != 2278 else []
    assert link.commands == expected
    assert link.reg[40] == 1
    assert link.writes[-1] == _ENABLE
    assert link.packets[-1] == _READ_STATE
    if expected:
        assert link.packets[link.packets.index(_ENABLE) - 1] == _READ_STATE
    station.clock.sleep(0.04)
    pair.step()
    assert link.commands == expected
    station.robot.msg.value = angle
    station.clock.sleep(0.04)
    assert pair.step()["command_count"] == target
    assert link.commands == [*expected, target]
    pair.close()
    pair.close()
    assert (
        station.robot.move_gripper_deg.call_args_list == [call(63.985, force=0.3)] * 3
    )
    assert not pair.ready
    _check_release(link)


@pytest.mark.parametrize("reason", ["lock", "status", "fault"])
def test_fault_after_engagement_releases_follower(station, reason):
    pair = _settle(station)
    pair.step()
    assert station.link.reg[40] == 1
    if reason == "lock":
        station.robot.locked = False
    elif reason == "status":
        station.robot.msg.status_code = 0xC0
    else:
        station.link.reg[65] = 1
    station.clock.sleep(0.04)
    with pytest.raises(RuntimeError):
        pair.step()
    assert station.link.commands == [2278]
    station.robot.move_gripper_deg.assert_called_once()
    _check_release(station.link)


@pytest.mark.parametrize("error", ["ignored", "no_ack"])
def test_uncertain_enable_is_not_retried_and_releases(station, error):
    pair = _settle(station)
    station.link.failure = error
    with pytest.raises(RuntimeError):
        pair.step()
    assert station.link.writes.count(_ENABLE) == 1
    station.robot.move_gripper_deg.assert_not_called()
    assert station.link.commands == [2278]
    _check_release(station.link)


def test_unconfirmed_hold_prevents_enable(station):
    pair = _settle(station)
    station.link.failure = "goal_ignored"
    with pytest.raises(RuntimeError):
        pair.step()
    assert station.link.closed and station.link.commands == [2278]
    assert len(station.link.writes) == 1


def test_unconfirmed_release_is_reported(station):
    pair = _settle(station)
    pair.step()
    station.link.failure = "stuck_on"
    with pytest.raises(RuntimeError, match="卸力"):
        pair.close()
    assert station.link.closed and not pair.ready
    assert station.link.packets[-2:] == [_DISABLE, _READ_ENABLE]


@pytest.mark.parametrize(
    ("address", "value"),
    [(40, 1), (42, 1800), (48, 201), (60, 30), (67, 2300), (69, 100)],
)
def test_unsafe_takeover_never_writes(station, address, value):
    if address == 40:
        station.link.reg[40] = value
    else:
        station.link.set_word(address, value)
    with pytest.raises(RuntimeError):
        station.make().open()
    assert station.link.closed and not station.link.writes


@pytest.mark.parametrize(("field", "value"), [("value", 61), ("status_code", 0xC0)])
def test_master_mismatch_never_writes(station, field, value):
    setattr(station.robot.msg, field, value)
    with pytest.raises(RuntimeError):
        station.make().open()
    assert station.link.closed and not station.link.writes


def test_observe_cannot_request_managed_enable(station):
    station.config["mode"] = "observe"
    with pytest.raises(ValueError):
        station.make()
    assert not station.link.requests


def test_right_spring_communication_fault_releases_left(station):
    pair = _settle(station)
    station.robot.move_gripper_deg.side_effect = RuntimeError("CAN 发送失败")
    with pytest.raises(RuntimeError, match="CAN 发送失败"):
        pair.step()
    station.robot.move_gripper_deg.assert_called_once()
    _check_release(station.link)


def test_optional_spring_and_gripper_status(station):
    station.make()
    assert gripper_status() == {
        "gripper_configured": True,
        "gripper_mode": "follow",
        "gripper_managed": True,
        "gripper_spring": True,
    }
    station.config.pop("master_spring")
    pair = _settle(station)
    assert not gripper_status()["gripper_spring"]
    pair.step()
    pair.close()
    station.robot.move_gripper_deg.assert_not_called()
    _check_release(station.link)


@pytest.mark.parametrize(
    ("key", "value"), [("force_n", 0.31), ("command_deg", 86), ("rest_deg", 10)]
)
def test_invalid_spring_cannot_open_hardware(station, key, value):
    station.config["master_spring"][key] = value
    with pytest.raises(ValueError):
        station.make()
    assert gripper_status()["gripper_mode"] == "invalid"
    assert not station.link.requests
    station.robot.move_gripper_deg.assert_not_called()


def test_calibrated_closure_and_wrap(station):
    cal = Calibration(**station.config["calibration"])
    assert cal.target(4.1) == cal.target(11.2) == 1944
    assert cal.target(100) == 2699
    with pytest.raises(RuntimeError, match="回绕"):
        cal.target(0.1)


def test_cannot_enable_if_goal_or_position_changed_during_takeover(station):
    pair = _settle(station)
    station.link.set_word(42, 2280)
    with pytest.raises(RuntimeError, match="改写"):
        pair.step()
    assert not station.link.writes


@pytest.mark.parametrize(("position", "width"), [(1938, "3.8"), (2200, "62.3")])
def test_unaligned_opening_reports_width_without_chasing(station, position, width):
    station.link.set_word(56, position)
    station.link.set_word(67, position)
    with pytest.raises(RuntimeError) as error:
        station.make().open()
    assert f"左爪当前开度 {width} mm，目标约 78.9 mm" in str(error.value)
    assert not station.link.writes
    station.robot.move_gripper_deg.assert_not_called()


@pytest.mark.parametrize("fault", ["lock", "load", "stall", "recovered"])
def test_managed_wait_keeps_monitoring_and_releases_on_fault(station, fault):
    pair = _settle(station)
    pair.step()
    station.robot.msg.value = 52
    for _ in range(2):
        station.clock.sleep(0.04)
        pair.step()
    assert station.link.commands[-1] == 2272
    station.clock.sleep(0.04)
    assert pair.step()["command_count"] is None
    assert station.robot.move_gripper_deg.call_count == 4
    if fault == "recovered":
        station.link.set_word(56, 2271)
        station.clock.sleep(0.04)
        assert pair.step()["command_count"] == 2269
        pair.close()
    else:
        if fault == "lock":
            station.robot.locked = False
        elif fault == "load":
            station.link.set_word(60, 200)
        else:
            for _ in range(2):
                station.clock.sleep(0.04)
                assert pair.step()["command_count"] is None
        station.clock.sleep(0.04)
        with pytest.raises(RuntimeError, match="失锁|反馈异常|未跟上"):
            pair.step()
        assert station.link.commands[-1] == 2272
    _check_release(station.link)


def test_reopen_after_offline_realignment(station):
    pair = _settle(station)
    pair.step()
    station.robot.msg.value = 54
    station.clock.sleep(0.04)
    pair.step()
    assert station.link.commands[-1] == 2275
    pair.close()
    _check_release(station.link)
    # 已卸力且现场重新对齐。上轮目标仍在 RAM 中，不能先使能再追目标。
    station.link.closed = False
    station.link.requests.clear()
    station.robot.msg.value = 56.438
    pair.open()
    for _ in range(127):
        pair.step()
        station.clock.sleep(0.04)
    assert station.link.commands[-1] == 2278
    assert pair.ready
    pair.close()
    _check_release(station.link)


def test_preflight_gap_restarts_full_read_only_check_once(station, caplog):
    pair = station.make()
    pair.open()
    pair.step()
    for _ in range(123):
        station.clock.sleep(0.04)
        pair.step()
    station.clock.sleep(0.02)
    pair.step()  # 节流的一轮
    station.clock.sleep(0.10)
    pair.step()
    assert "采样间隔 120.0 ms" in caplog.text
    assert "调用间隔 100.0 ms" in caplog.text
    for _ in range(124):
        station.clock.sleep(0.04)
        pair.step()
    assert not pair.ready and not station.link.writes
    station.robot.move_gripper_deg.assert_not_called()
    station.clock.sleep(0.05)
    pair.step()
    assert pair.ready and station.link.writes.count(_ENABLE) == 1
    pair.close()
    _check_release(station.link)


@pytest.mark.parametrize("cause", ["twice", "long", "changed", "stale"])
def test_preflight_gap_cannot_hide_invalid_state(station, cause):
    pair = station.make()
    pair.open()
    pair.step()
    if cause == "twice":
        station.clock.sleep(0.12)
        pair.step()
    if cause == "changed":
        station.link.set_word(42, 2278)
    if cause == "stale":
        station.robot.delay = 0.12
    station.clock.sleep(0.16 if cause == "long" else 0.12)
    with pytest.raises(RuntimeError, match="控制周期超时|其他程序改写|过期"):
        pair.step()
    assert station.link.closed and not station.link.writes
    station.robot.move_gripper_deg.assert_not_called()


def test_armed_timeout_releases_without_retry(station):
    pair = _settle(station)
    pair.step()
    assert pair.ready
    station.clock.sleep(0.11)
    with pytest.raises(RuntimeError, match="夹爪控制周期超时.*110.0 ms") as error:
        pair.step()
    assert "调用间隔" in error.value.__notes__[0]
    station.robot.move_gripper_deg.assert_called_once()
    _check_release(station.link)
