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
    auto_enable = True
    after_position = None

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
        if request[5] not in (40, 48):
            size = super().write(request)
            if request[4] == 3:
                if self.auto_enable:
                    self.reg[40] = 1
                if self.failure == "goal_ignored":
                    self.set_word(42, 2279)
                if self.after_position:
                    self.after_position()
            return size
        assert request[:3] == b"\xff\xff\x01"
        assert sum(request[2:]) % 256 == 255 and len(request) == request[3] + 4
        self.requests.append(request)
        packet = request[4:-1]
        if packet == _READ_ENABLE:
            data = self.reg[40:41]
        elif packet == bytes((2, 48, 2)):
            data = self.reg[48:50]
        elif packet[:2] == bytes((3, 48)):
            assert len(packet) == 4
            self.reg[48:50] = packet[2:]
            data = b""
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
        if (packet == _ENABLE and self.failure == "no_ack") or (
            packet[0:2] == bytes((3, 48)) and self.failure == "torque_no_ack"
        ):
            self.pending = b""
        return len(request)


@pytest.fixture
def opening_station(rig, monkeypatch):
    rig.config.clear()
    rig.config.update(json.loads(_CONFIG.read_text()))
    rig.robot.move_gripper_deg = Mock()
    rig.robot.msg.status_code = 0x40
    rig.robot.msg.value = 56.438
    rig.link = ManagedLink()
    monkeypatch.setattr(st3215, "_serial", lambda name: rig.link)
    monkeypatch.setattr(st3215, "time", rig.clock)
    return rig


@pytest.fixture
def station(opening_station):
    # 兼容仍使用原始开度映射、不自动张开的配置。
    opening_station.config.pop("open_on_start")
    opening_station.config.pop("grip_on_contact")
    opening_station.config.pop("squeeze")
    return opening_station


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
    assert link.writes.count(_DISABLE) == 1
    start = link.packets.index(_DISABLE)
    assert link.packets[start : start + 3] == [_DISABLE, _READ_ENABLE, _READ_ENABLE]
    tail = link.packets[start + 3 :]
    if tail:
        read_limit = bytes((2, 48, 2))
        assert tail == [read_limit, bytes((3, 48, 200, 0)), read_limit, _READ_ENABLE]
        assert link.reg[48:50] == bytes((200, 0))


def test_home_keeps_connections_and_restarts_full_alignment(station, monkeypatch):
    link = station.link
    serial = Mock(return_value=link)
    monkeypatch.setattr(st3215, "_serial", serial)
    pair = _settle(station)
    with pytest.raises(RuntimeError, match="未就绪"):
        pair.pause_for_home()
    pair.step()
    pair.pause_for_home()
    assert not pair.ready and not link.closed and not link.reg[40]
    assert link.packets[-3:] == [_DISABLE, _READ_ENABLE, _READ_ENABLE]
    with pytest.raises(RuntimeError, match="已暂停"):
        pair.step()
    station.clock.sleep(8)
    # 仍在对位容差内，接管时应停在实测位置，不追旧目标或右端位置。
    link.set_word(56, 2266)
    link.set_word(67, 2266)
    pair.resume_after_home()
    assert not pair.ready and not link.closed
    with pytest.raises(RuntimeError, match="未暂停"):
        pair.resume_after_home()
    for _ in range(125):
        assert pair.step()["command_count"] is None and not pair.ready
        station.clock.sleep(0.04)
    assert link.commands == [2278] and link.writes.count(_DISABLE) == 1
    assert not link.reg[40]
    station.robot.move_gripper_deg.assert_called_once()
    station.clock.sleep(0.01)
    assert pair.step()["command_count"] is None
    assert pair.ready and link.reg[40] and link.commands == [2278, 2266]
    assert station.robot.move_gripper_deg.call_count == 2
    serial.assert_called_once()
    assert station.robot.registrations == 1
    pair.close()
    assert link.closed and not link.reg[40] and link.writes.count(_DISABLE) == 2


def test_home_aborts_when_release_cannot_be_confirmed(station):
    pair = _settle(station)
    pair.step()
    station.link.failure = "stuck_on"
    with pytest.raises(RuntimeError, match="无法确认左夹爪已卸力"):
        pair.pause_for_home()
    assert station.link.closed and not pair.ready
    assert station.link.writes.count(_DISABLE) == 3
    assert station.link.commands == [2278]
    station.robot.move_gripper_deg.assert_called_once()


def test_home_aborts_if_feedback_expires_during_release(station):
    pair = _settle(station)
    pair.step()
    write = station.link.write

    def delayed(request):
        if request[4:-1] == _DISABLE:
            station.clock.sleep(0.11)
        return write(request)

    station.link.write = delayed
    with pytest.raises(RuntimeError, match="反馈已过期"):
        pair.pause_for_home()
    _check_release(station.link)


def test_home_cannot_take_over_external_enable(station):
    pair = _settle(station)
    pair.step()
    pair.pause_for_home()
    station.link.reg[40] = 1
    with pytest.raises(RuntimeError, match="控制归属"):
        pair.resume_after_home()
    assert station.link.closed and station.link.reg[40] == 1
    assert station.link.writes.count(_DISABLE) == 1
    assert station.link.commands == [2278]


@pytest.mark.parametrize("resume", [False, True])
@pytest.mark.parametrize(
    ("fault", "reason"),
    [
        ("rest", "休止位"),
        ("offset", "对位|对齐开度"),
        ("goal", "改写"),
        ("config", "配置已变更"),
        ("lock", "失锁"),
        ("stale", "反馈过期"),
    ],
)
def test_home_requires_fresh_aligned_pair(station, resume, fault, reason):
    pair = _settle(station)
    pair.step()
    if resume:
        pair.pause_for_home()
        station.clock.sleep(8)
    if fault == "rest":
        station.robot.msg.value = 60
    elif fault == "offset":
        station.link.set_word(56, 2200)
        station.link.set_word(67, 2200)
    elif fault == "goal":
        station.link.set_word(42, 2279)
    elif fault == "config":
        station.config.pop("master_spring")
        station.path.write_text(json.dumps(station.config))
    elif fault == "lock":
        station.robot.locked = False
    elif fault == "stale":
        station.robot.delay = 0.11
    with pytest.raises(RuntimeError, match=reason):
        if resume:
            pair.resume_after_home()
        else:
            pair.pause_for_home()
    assert not pair.ready and station.link.closed
    assert station.link.commands == [2278]
    assert station.link.writes.count(_DISABLE) == 1
    station.robot.move_gripper_deg.assert_called_once()


@pytest.mark.parametrize("mode", ["observe", "follow"])
def test_home_never_switches_unmanaged_torque(rig, mode):
    if mode == "observe":
        rig.config.update(mode=mode, calibration=None)
        rig.link.reg[40] = 0
    pair = rig.settled()
    assert pair.ready
    pair.pause_for_home()
    rig.clock.sleep(6)
    pair.resume_after_home()
    assert not pair.ready
    for _ in range(127):
        pair.step()
        rig.clock.sleep(0.04)
    assert pair.ready
    pair.close()
    assert all(request[4] == 2 for request in rig.link.requests)


@pytest.mark.parametrize(
    ("goal", "angle", "target"), [(2279, 58, 2290), (2278, 54, 2249), (2060, 54, 2249)]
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
    expected = [2278]
    assert link.commands == expected
    assert link.reg[40] == 1
    assert len(link.writes) == 1
    assert _ENABLE not in link.writes
    assert link.packets[-1] == _READ_STATE
    station.clock.sleep(0.04)
    pair.step()
    assert link.commands == expected
    station.robot.msg.value = angle
    station.clock.sleep(0.04)
    assert pair.step()["command_count"] == target
    assert link.commands == [*expected, target]
    assert link.profiles == [(5, 0, 100), (100, 0, 3000)]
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
    station.config.pop("position_enables_torque")
    station.link.set_word(42, 2278)
    pair = _settle(station)
    station.link.failure = error
    with pytest.raises(RuntimeError):
        pair.step()
    assert station.link.writes.count(_ENABLE) == 1
    station.robot.move_gripper_deg.assert_not_called()
    assert not station.link.commands
    _check_release(station.link)


def test_unconfirmed_hold_prevents_enable(station):
    pair = _settle(station)
    station.link.failure = "goal_ignored"
    with pytest.raises(RuntimeError, match="目标应为 2278，回读 2279"):
        pair.step()
    assert station.link.closed and station.link.commands == [2278]
    assert _ENABLE not in station.link.writes
    _check_release(station.link)


@pytest.mark.parametrize("auto_enable", [True, False])
def test_position_write_may_enable_without_a_second_command(station, auto_enable):
    link = station.link
    link.auto_enable = auto_enable
    if not auto_enable:
        station.config.pop("position_enables_torque")
    link.set_word(56, 2266)
    link.set_word(67, 2266)
    pair = _settle(station)
    link.after_position = lambda: link.set_word(69, 0x8004)
    state = pair.step()
    assert state["follower_enabled"] and state["follower_goal"] == 2266
    assert pair.ready and state["command_count"] is None
    assert link.commands == [2266]
    assert link.writes.count(_ENABLE) == int(not auto_enable)
    if auto_enable:
        assert link.packets[-2:] == [_READ_STATE, _READ_STATE]
    station.robot.move_gripper_deg.assert_called_once_with(63.985, force=0.3)
    pair.close()
    _check_release(link)


@pytest.mark.parametrize(
    ("goal", "auto_enable"), [(2279, True), (2266, True), (2266, False)]
)
def test_delayed_torque_bit_after_one_valid_unloaded_frame(station, goal, auto_enable):
    # 2080 现场原位写入：首帧仍未使能、电流 1→0，次帧报告使能。
    link = station.link
    link.set_word(56, 2266)
    link.set_word(67, 2266)
    link.set_word(42, goal)
    if not auto_enable:
        station.config.pop("position_enables_torque")
    link.set_word(69, 1)
    pair = _settle(station)
    previous = link.write

    def delayed(request):
        size = previous(request)
        if request[4] == 3 and request[5:7] != bytes((40, 0)):
            link.reg[40] = 0
            link.set_word(69, 0)
            link.on_read = enable_next_frame
        return size

    def enable_next_frame():
        link.on_read = None
        link.reg[40] = 1

    link.write = delayed
    snapshot = pair.step()
    assert snapshot["follower_enabled"] and snapshot["follower_count"] == 2266
    assert pair.ready and len(link.writes) == 1
    if auto_enable:
        assert link.commands == [2266] and _ENABLE not in link.writes
    else:
        assert link.writes == [_ENABLE]
    station.robot.move_gripper_deg.assert_called_once_with(63.985, force=0.3)
    pair.close()
    _check_release(link)


def test_wait_for_torque_bit_cannot_bypass_freshness(station):
    pair = _settle(station)
    link = station.link

    def arm_delay():
        link.on_read = lambda: station.clock.sleep(0.04)

    link.after_position = arm_delay
    with pytest.raises(RuntimeError, match="过期"):
        pair.step()
    assert link.commands == [2278] and _ENABLE not in link.writes
    station.robot.move_gripper_deg.assert_not_called()
    _check_release(link)


@pytest.mark.parametrize("result", ["late", "missing", "stale"])
def test_no_extra_enable_when_both_initial_frames_show_torque_off(station, result):
    link = station.link
    link.auto_enable = False
    pair = _settle(station)
    reads = 0

    def delay():
        nonlocal reads
        reads += 1
        if reads == 2 and result != "missing":
            link.reg[40] = 1
        if reads == 3 and result == "stale":
            station.clock.sleep(0.04)

    link.after_position = lambda: setattr(link, "on_read", delay)
    if result == "late":
        pair.step()
        assert pair.ready
        pair.close()
    else:
        with pytest.raises(RuntimeError, match="未确认使能|过期"):
            pair.step()
        station.robot.move_gripper_deg.assert_not_called()
    assert reads == 3 and link.commands == [2278] and _ENABLE not in link.writes
    _check_release(link)


@pytest.mark.parametrize(
    ("address", "value", "reason"),
    [
        (42, 2279, "目标应为"),
        (48, 199, "限矩"),
        (31, 1, "零点偏移"),
        (9, 1, "下限"),
        (11, 4094, "上限"),
        (56, 2280, "实测"),
        (67, 2276, "反馈目标"),
        (58, 1, "速度"),
        (66, 1, "移动标志"),
        (60, 31, "负载"),
        (69, 0x801F, "电流"),
        (62, 120, "电压"),
        (63, 37, "温度"),
    ],
)
def test_auto_enable_rejects_unsafe_readback(station, address, value, reason):
    pair = _settle(station)
    link = station.link
    link.auto_enable = True

    def change():
        if address in (62, 63, 66):
            link.reg[address] = value
        else:
            link.set_word(address, value)

    link.after_position = change
    with pytest.raises(RuntimeError, match=reason) as err:
        pair.step()
    assert "接管前" in err.value.__notes__[0] and "回读" in err.value.__notes__[0]
    assert link.commands == [2278] and _ENABLE not in link.writes
    station.robot.move_gripper_deg.assert_not_called()
    _check_release(link)


@pytest.mark.parametrize("fault", ["ack", "write", "lock", "stale", "disabled"])
def test_auto_enable_uncertainty_always_releases(station, fault):
    pair = _settle(station)
    link = station.link
    link.auto_enable = True

    def disrupt():
        if fault == "ack":
            link.pending = b""
        if fault == "write":
            raise OSError("write timeout")
        if fault == "lock":
            station.robot.locked = False
        if fault == "stale":
            station.clock.sleep(0.04)
        if fault == "disabled":
            # 第一帧已使能，第二帧使能位消失。
            link.on_read = lambda: link.reg.__setitem__(40, 0)

    link.after_position = disrupt
    with pytest.raises((RuntimeError, OSError)):
        pair.step()
    assert link.commands == [2278] and _ENABLE not in link.writes
    station.robot.move_gripper_deg.assert_not_called()
    _check_release(link)


@pytest.mark.parametrize(("address", "value"), [(69, 5), (60, 1), (56, 2277)])
def test_explicit_enable_still_requires_unloaded_at_target(station, address, value):
    station.link.auto_enable = False
    station.config.pop("position_enables_torque")
    pair = _settle(station)
    link = station.link
    link.after_position = lambda: link.set_word(address, value)
    with pytest.raises(RuntimeError, match="原位接管失败"):
        pair.step()
    assert _ENABLE not in link.writes
    station.robot.move_gripper_deg.assert_not_called()
    _check_release(link)


def test_unconfirmed_release_is_reported(station):
    pair = _settle(station)
    pair.step()
    station.link.failure = "stuck_on"
    with pytest.raises(RuntimeError, match="卸力"):
        pair.close()
    assert station.link.closed and not pair.ready
    assert station.link.packets[-2:] == [_DISABLE, _READ_ENABLE]


def test_late_torque_enable_after_failed_write_is_caught_by_release(station):
    pair = _settle(station)
    link = station.link
    previous = link.write

    def delayed(request):
        size = previous(request)
        if (
            link.packets[-2:] == [_DISABLE, _READ_ENABLE]
            and link.writes.count(_DISABLE) == 1
        ):
            link.reg[40] = 1  # 第一次回读后力矩再次开启
        return size

    link.write = delayed
    link.after_position = lambda: setattr(link, "pending", b"")
    with pytest.raises(RuntimeError, match="响应超时"):
        pair.step()
    assert link.closed and not link.reg[40]
    assert link.commands == [2278] and link.writes.count(_DISABLE) == 2
    assert _ENABLE not in link.writes
    assert link.packets[-3:] == [_DISABLE, _READ_ENABLE, _READ_ENABLE]
    station.robot.move_gripper_deg.assert_not_called()


def test_position_enable_requires_managed_left(station):
    station.config["manage_follower"] = False
    with pytest.raises(ValueError, match="托管左夹爪"):
        station.make()
    assert not station.link.requests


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
        "gripper_open_on_start": False,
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
    station.config.pop("fast_follow")  # 无快速配置仍按原步长跟随。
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
        with pytest.raises(RuntimeError, match="失锁|负载达到限矩|未跟上"):
            pair.step()
        assert station.link.commands[-1] == 2272
    _check_release(station.link)


def test_reopen_after_offline_realignment(station):
    pair = _settle(station)
    pair.step()
    station.robot.msg.value = 54
    station.clock.sleep(0.04)
    pair.step()
    assert station.link.commands[-1] == 2249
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
    assert pair.ready and station.link.commands == [2278]
    assert _ENABLE not in station.link.writes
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


def _tracking(station):
    pair = _settle(station)
    pair.step()
    assert pair.ready and station.link.commands == [2278]

    def tick(angle, position=None):
        station.robot.msg.value = angle
        if position is not None:
            station.link.set_word(56, position)
        station.clock.sleep(0.04)
        return pair.step()["command_count"]

    return pair, tick


def test_fast_close_and_release_replay(station):
    # 理想舵机每轮能到达上次目标。只测软件指令和周期数，不代表实物速度。
    pair, tick = _tracking(station)
    link = station.link
    for first, angle, end in [(38, 11.2, 1944), (42, 56.438, 2274)]:
        assert tick(first, link.commands[-1]) is None
        before = len(link.commands)
        for _ in range(11):
            last = link.commands[-1]
            goal = tick(angle, last)
            assert 0 < abs(goal - last) <= 32
            assert 1944 <= goal <= 2699
        assert link.commands[-1] == end and len(link.commands) == before + 11
        assert tick(angle, end) is None
    assert link.profiles == [(5, 0, 100)] + [(100, 0, 3000)] * 22
    pair.close()
    _check_release(link)


def test_recorded_fast_master_angles_with_simulated_follower(station):
    # 12 月 6 日主爪记录 17:38:51.530 起的角度序列。左端用当前标定模拟。
    pair, tick = _tracking(station)
    angles = [52.008, 48.231, 42.903, 31.779, 15.591, 10.047, 11.971, 13.449]
    goals = [tick(angle, station.link.commands[-1]) for angle in angles]
    # 连续两帧超过 10°，首帧暂缓，次帧确认后继续跟随。
    assert goals[3] is None and goals[4] == goals[2] - 32
    assert all(a > b for a, b in zip(station.link.commands, station.link.commands[1:]))
    assert pair.ready
    pair.close()
    _check_release(station.link)


def test_fast_grip_no_backlog_and_immediate_reversal(station):
    pair, tick = _tracking(station)
    assert tick(52) == 2246
    # 即使左爪每轮只能走 7 格，也按实测向前限制，不会因持续运动误判受阻。
    for i in range(1, 8):
        position = 2278 - 7 * i
        assert tick(48, position) == position - 32
    assert tick(56.438, position) == position + 32
    assert tick(56.438, position + 32) == 2274
    assert tick(56.438, 2274) is None
    pair.close()
    _check_release(station.link)


def test_fast_grip_single_spike_cannot_move_follower(station):
    pair, tick = _tracking(station)
    assert tick(4.1) is None
    assert tick(56.438) is None
    assert tick(100) is None
    assert tick(56.49) is None
    assert station.link.commands == [2278]
    pair.close()
    _check_release(station.link)


def test_cached_sample_cannot_confirm_jump_or_repeat_spring(station):
    pair, tick = _tracking(station)
    assert tick(30) is None
    calls = station.robot.move_gripper_deg.call_count
    get_status = station.robot.get_gripper_status
    station.robot.get_gripper_status = Mock(return_value=get_status())
    assert tick(30) is None
    assert station.robot.move_gripper_deg.call_count == calls
    station.robot.get_gripper_status = get_status
    assert tick(28) == 2246
    assert tick(56.438, 2255) is None
    assert tick(56.438, 2255) == 2274
    pair.close()
    _check_release(station.link)


@pytest.mark.parametrize(
    ("fault", "reason"),
    [
        ("wrap", "回绕"),
        ("expired", "反馈过期"),
        ("backwards", "时间倒退"),
        ("inconsistent", "时间戳未更新"),
        ("lock", "失锁"),
        ("load", "负载达到限矩.*负载原值 200"),
        ("goal", "改写"),
        ("lag", "偏差 39"),
        ("profile", "跟随运动参数"),
    ],
)
def test_fast_tracking_fault_stops_and_releases(station, fault, reason):
    pair, tick = _tracking(station)
    assert tick(52) == 2246
    angle = 52
    if fault == "wrap":
        angle = 0.1
    elif fault == "expired":
        station.robot.delay = 0.11
    elif fault == "backwards":
        station.robot.delay = 0.06
    elif fault == "inconsistent":
        station.robot.get_gripper_status = Mock(
            return_value=station.robot.get_gripper_status()
        )
        angle = 40
    elif fault == "lock":
        station.robot.locked = False
    elif fault == "load":
        station.link.set_word(60, 200)
    elif fault == "goal":
        station.link.set_word(42, 2270)
    elif fault == "lag":
        station.link.set_word(56, 2285)
    elif fault == "profile":
        station.link.set_word(46, 100)
    with pytest.raises(RuntimeError, match=reason):
        tick(angle)
    assert not pair.ready and station.link.commands == [2278, 2246]
    _check_release(station.link)


def test_fast_tracking_stall_survives_jitter_and_new_target(station):
    pair, tick = _tracking(station)
    assert tick(52) == 2246
    assert tick(52, 2277) is None
    assert tick(54, 2278) == 2249
    with pytest.raises(RuntimeError, match="未跟上.*实测 2277"):
        tick(54, 2277)
    assert not pair.ready and station.link.commands == [2278, 2246, 2249]
    _check_release(station.link)


def test_progress_measured_from_reversal_position(station):
    pair, tick = _tracking(station)
    assert tick(52) == 2246
    assert tick(52, 2276) is None
    assert tick(60, 2276) == 2308
    assert tick(60, 2279) == 2311
    pair.close()
    _check_release(station.link)


def test_fast_profile_cannot_run_unmanaged(station):
    station.config.update(position_enables_torque=False, manage_follower=False)
    with pytest.raises(ValueError, match="快速跟随仅适用于托管左夹爪"):
        station.make()
    assert not station.link.requests
