"""双臂与夹爪联调，仅替换 SDK、串口和时钟。"""

import json
import math
import os
from pathlib import Path
from threading import Event
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from test_gripper_2080 import _CONFIG, _DISABLE, _READ_ENABLE, _READ_STATE, ManagedLink
from test_gripper_shadow import Link, Robot

from vla_datacenter.configs import get_arms
from vla_datacenter.drivers.arm import control, nero
from vla_datacenter.drivers.gripper import agx, st3215
from vla_datacenter.runtime import grippers, motion


@pytest.fixture
def rig(robot, monkeypatch, tmp_path):
    clock = robot.clock
    for module in (motion, agx, grippers):
        monkeypatch.setattr(module, "time", clock)
    monkeypatch.setattr(control, "_PROC", tmp_path)
    monkeypatch.setattr(motion, "_gravity", lambda: Mock(torque=lambda q: (0.0,) * 7))
    left, right = robot, type(robot)()
    right.clock = clock
    master = Robot(clock)
    left.init_effector = Mock(side_effect=AssertionError("左夹爪应走串口"))
    right.init_effector = Mock(return_value=master)
    devices = {}
    for side, arm in (("left", left), ("right", right)):
        config = get_arms()[side]
        arm.version = config.firmware_version
        arm.status.mode_feedback = 6
        devices[config.channel] = arm
    monkeypatch.setattr(
        nero, "_create_robot", lambda channel, firmware: devices[channel]
    )

    port = "/dev/serial/by-id/usb-sim"
    path = tmp_path / "gripper.json"
    path.write_text(json.dumps({"mode": "observe", "port": port, "servo_id": 1}))
    path.chmod(0o600)
    monkeypatch.setenv("VLA_GRIPPER_CONFIG", str(path))
    links = []

    def serial(name):
        assert name == port and left.connected and right.connected
        for channel in devices:
            assert control.observe_control_lock(channel) == (True, os.getpid())
        links.append(Link())
        return links[-1]

    monkeypatch.setattr(st3215, "_serial", serial)
    pair = motion.MotionPair()
    try:
        yield SimpleNamespace(
            pair=pair, left=left, right=right, master=master, links=links
        )
    finally:
        pair.close()
    assert pair.gripper_snapshot is None
    assert all(link.closed and not link.commands for link in links)
    for channel, device in devices.items():
        assert not device.connected
        assert control.observe_control_lock(channel) == (False, None)


def test_observe_reopens_serial_and_reuses_right_sdk(rig):
    pair = rig.pair
    pair.open()
    assert not rig.links
    rig.right.init_effector.assert_not_called()
    for cycle in (1, 2):
        rig.master.msg.value = 50 + cycle
        pair.prepare_shadow()
        assert len(rig.links) == cycle and not rig.links[-1].closed
        assert pair.gripper_snapshot is None
        rig.links[-1].set_word(56, 2200 + cycle)
        pair.step()
        snapshot = pair.gripper_snapshot
        assert snapshot["mode"] == "observe" and snapshot["command_count"] is None
        assert snapshot["master_deg"] == 50 + cycle
        assert snapshot["follower_count"] == 2200 + cycle
        snapshot.clear()
        assert pair.gripper_snapshot["master_deg"] == 50 + cycle
        if cycle == 1:
            pair.finish_shadow()
            assert rig.links[-1].closed and pair.gripper_snapshot is None
            assert rig.left.connected and rig.right.connected
    rig.left.init_effector.assert_not_called()
    rig.right.init_effector.assert_called_once_with("agx_gripper")


@pytest.fixture
def configured(rig, monkeypatch):
    clock = rig.left.clock
    link = ManagedLink()
    serial = Mock(return_value=link)
    monkeypatch.setattr(st3215, "_serial", serial)
    monkeypatch.setattr(st3215, "time", clock)
    path = Path(os.environ["VLA_GRIPPER_CONFIG"])
    path.write_bytes(_CONFIG.read_bytes())
    rig.master.msg.status_code = 0x40
    rig.master.msg.value = 56.438
    rig.master.move_gripper_deg = Mock()
    for robot in (rig.left, rig.right):
        robot.angles = [0.0] * 7

        def move(*, device=robot, send=robot.move_mit, **cmd):
            send(**cmd)
            device.angles[cmd["joint_index"] - 1] = cmd["p_des"]

        robot.move_mit = move
    rig.link, rig.serial = link, serial
    rig.pair.open()
    return rig


@pytest.fixture
def managed(configured):
    rig = configured
    pair, link, clock = rig.pair, rig.link, rig.left.clock
    pair.prepare_shadow()
    for _ in range(200):
        pair.step()
        if link.commands:
            link.set_word(56, link.commands[-1])
            link.set_word(67, link.commands[-1])
        if pair.ready:
            break
        clock.sleep(0.04)
    assert pair.ready and link.reg[40]
    assert link.commands[0] == 2278 and link.commands[-1] == 2699
    return rig


_RELEASE = [_DISABLE, _READ_ENABLE, _READ_ENABLE]


def _require_release_before_motion(rig):
    link = rig.link
    before = len(link.requests)
    for arm in (rig.left, rig.right):

        def move(*, send=arm.move_mit, **cmd):
            assert not link.closed and not link.reg[40]
            assert [r[4:-1] for r in link.requests[before:]] == _RELEASE
            send(**cmd)

        arm.move_mit = move


@pytest.mark.parametrize("enabled", [0, 1])
@pytest.mark.parametrize("angle", [0.0, 4.0])
def test_standalone_home_only_disables_left_gripper(
    configured, monkeypatch, enabled, angle
):
    rig = configured
    factory = Mock(side_effect=AssertionError("独立回位不接管夹爪"))
    monkeypatch.setattr(motion, "create_gripper_pair", factory)
    rig.link.reg[40] = enabled
    rig.link.set_word(60, 80)
    rig.master.msg.value = 12
    _require_release_before_motion(rig)
    rig.pair.home([angle] + [0.0] * 6, [0.0] * 7, Event())
    assert rig.link.packets == _RELEASE and rig.link.closed and not rig.link.reg[40]
    assert rig.pair.gripper_snapshot is None
    assert (
        rig.left.angles[0] == rig.right.angles[0] == pytest.approx(math.radians(angle))
    )
    rig.serial.assert_called_once()
    factory.assert_not_called()
    rig.right.init_effector.assert_not_called()
    rig.master.move_gripper_deg.assert_not_called()


@pytest.mark.parametrize("mode", ["observe", "follow"])
def test_standalone_home_leaves_unmanaged_grippers_disconnected(rig, mode):
    if mode == "follow":
        path = Path(os.environ["VLA_GRIPPER_CONFIG"])
        config = json.loads(path.read_text())
        config.update(
            mode=mode, calibration=json.loads(_CONFIG.read_text())["calibration"]
        )
        path.write_text(json.dumps(config))
    rig.pair.open()
    current = list(map(math.degrees, rig.left.angles))
    rig.pair.home(current, [0.0] * 7, Event())
    rig.right.init_effector.assert_not_called()
    assert not rig.links and not rig.left.sent and not rig.right.sent


def test_cancelled_home_does_not_open_left_gripper(configured):
    rig = configured
    stop = Event()
    stop.set()
    with pytest.raises(RuntimeError, match="取消"):
        rig.pair.home([4.0] + [0.0] * 6, [0.0] * 7, stop)
    rig.serial.assert_not_called()
    rig.right.init_effector.assert_not_called()
    assert not rig.link.requests and not rig.left.sent and not rig.right.sent


@pytest.mark.parametrize("fault", ["cancel", "stuck_on"])
def test_standalone_home_stops_before_motion_if_release_fails(configured, fault):
    rig = configured
    link, stop = rig.link, Event()
    link.reg[40] = 1
    if fault == "cancel":
        write = link.write

        def cancel_on_disable(request):
            size = write(request)
            if request[4:-1] == _DISABLE:
                stop.set()
            return size

        link.write = cancel_on_disable
    else:
        link.failure = "stuck_on"
    with pytest.raises(RuntimeError, match="取消" if fault == "cancel" else "卸力"):
        rig.pair.home([4.0] + [0.0] * 6, [0.0] * 7, stop)
    assert link.closed and link.packets[0] == _DISABLE
    assert set(link.packets) <= {_DISABLE, _READ_ENABLE}
    if fault == "cancel":
        assert link.packets == _RELEASE and not link.reg[40]
    assert not rig.left.sent and not rig.right.sent
    rig.right.init_effector.assert_not_called()
    rig.master.move_gripper_deg.assert_not_called()


def test_shadow_home_disables_without_preflight_on_existing_connection(managed):
    rig = managed
    rig.master.msg.value = 54
    rig.left.clock.sleep(0.04)
    rig.pair.step()
    assert rig.link.commands[-1] == 2667
    rig.link.set_word(56, 2667)
    rig.link.set_word(67, 2667)
    rig.link.set_word(60, 80)
    rig.left.clock.sleep(0.04)
    before = len(rig.link.requests)
    _require_release_before_motion(rig)
    rig.master.move_gripper_deg.reset_mock()
    rig.master.get_gripper_status = Mock(return_value=None)
    rig.pair.home([4.0] + [0.0] * 6, [0.0] * 7, Event(), resume_shadow=True)
    assert rig.left.angles[0] == rig.right.angles[0] == pytest.approx(math.radians(4))
    assert rig.link.packets[before:] == _RELEASE
    rig.master.get_gripper_status.assert_not_called()
    rig.master.move_gripper_deg.assert_not_called()
    assert not rig.link.closed and not rig.link.reg[40]
    assert not rig.pair.ready and rig.pair.gripper_snapshot is None
    rig.serial.assert_called_once()
    rig.right.init_effector.assert_called_once_with("agx_gripper")
    # 恢复标记不预读右端。直到下一轮影子采样才会发现反馈缺失。
    with pytest.raises(RuntimeError, match="主夹爪反馈缺失"):
        rig.pair.step()
    rig.master.get_gripper_status.assert_called_once()
    assert rig.link.packets[before:] == [*_RELEASE, _READ_STATE]
    assert rig.link.closed and not rig.link.reg[40]


def test_shadow_home_requires_confirmed_release_before_arm_targets(managed):
    rig = managed
    before = len(rig.link.requests)
    count = len(rig.left.sent), len(rig.right.sent)
    rig.link.failure = "stuck_on"
    rig.master.get_gripper_status = Mock(return_value=None)
    rig.master.move_gripper_deg.reset_mock()
    with pytest.raises(RuntimeError, match="卸力"):
        rig.pair.home([4.0] + [0.0] * 6, [0.0] * 7, Event(), resume_shadow=True)
    assert count == (len(rig.left.sent), len(rig.right.sent))
    assert rig.link.closed and rig.link.reg[40] and not rig.pair.ready
    assert set(rig.link.packets[before:]) == {_DISABLE, _READ_ENABLE}
    rig.master.get_gripper_status.assert_not_called()
    rig.master.move_gripper_deg.assert_not_called()


def test_managed_home_in_shadow_keeps_serial_and_rechecks_alignment(managed):
    rig = managed
    pair, link, clock = rig.pair, rig.link, rig.left.clock
    before_home = link.commands.copy()
    before = len(link.requests)
    rig.master.get_gripper_status = Mock(wraps=rig.master.get_gripper_status)
    springs = rig.master.move_gripper_deg.call_count
    assert springs > 0
    clock.sleep(0.04)
    pair.home([4.0] + [0.0] * 6, [0.0] * 7, Event(), resume_shadow=True)
    assert rig.left.angles[0] == rig.right.angles[0] == pytest.approx(math.radians(4))
    assert not link.closed and not link.reg[40] and not pair.ready
    assert link.packets[before:] == _RELEASE
    rig.master.get_gripper_status.assert_not_called()
    for _ in range(125):
        pair.step()
        assert not pair.ready and not link.reg[40]
        clock.sleep(0.04)
    assert rig.master.move_gripper_deg.call_count == springs
    clock.sleep(0.01)
    for _ in range(3):
        pair.step()
        clock.sleep(0.04)
    assert pair.ready and link.reg[40] and link.commands == [*before_home, 2699]
    assert rig.master.move_gripper_deg.call_count == springs + 3
    rig.serial.assert_called_once()
    rig.right.init_effector.assert_called_once_with("agx_gripper")
    pair.finish_shadow()
    assert link.closed and not link.reg[40]


@pytest.fixture
def slow_tick(managed, monkeypatch):
    rig = managed
    clock = rig.left.clock
    assert rig.pair.gripper_snapshot["follower_timestamp"] == clock.time()
    rig.left.sent.clear()
    rig.right.sent.clear()
    rig.master.move_gripper_deg.reset_mock()
    rig.master.get_gripper_status = Mock(wraps=rig.master.get_gripper_status)
    rig.master.msg.value = 54
    # 只延迟本轮首次关节读取，发送前的第二次位置校验不重复计时。
    read_angles = rig.left.get_joint_angles
    delay = iter((0.0282,))

    def delayed_angles():
        clock.sleep(next(delay, 0))
        return read_angles()

    monkeypatch.setattr(rig.left, "get_joint_angles", delayed_angles)
    return rig


def test_managed_grippers_sample_before_and_after_slow_arm_send(slow_tick):
    rig = slow_tick
    pair, link, clock = rig.pair, rig.link, rig.left.clock
    start = clock.time()
    samples = []
    link.on_read = lambda: samples.append((clock.time() - start) * 1000)
    writes = link.writes
    for arm, delay in ((rig.left, 0.054), (rig.right, 0.0077)):

        def delayed_send(*, send=arm.move_mit, wait=delay, **command):
            if command["joint_index"] == 1:
                # 补读必须在首条 MIT 目标之前完成，且不抢占本轮控制机会。
                assert samples == pytest.approx([47.8])
                rig.master.get_gripper_status.assert_called_once()
                rig.master.move_gripper_deg.assert_not_called()
                assert link.writes == writes
                clock.sleep(wait)
            send(**command)

        arm.move_mit = delayed_send

    clock.sleep(0.0196)
    pair.step()
    assert samples == pytest.approx([47.8, 109.5])
    assert rig.master.get_gripper_status.call_count == 2
    assert len(rig.left.sent) == len(rig.right.sent) == 7
    assert pair.ready and pair.gripper_snapshot["follower_timestamp"] == clock.time()
    assert pair.gripper_snapshot["command_count"] == 2667
    assert len(link.writes) == len(writes) + 1 and link.commands[-1] == 2667
    rig.master.move_gripper_deg.assert_called_once()


@pytest.mark.parametrize(
    ("fault", "reason"),
    [
        ("master", "主夹爪反馈"),
        ("follower", "电压"),
        ("timeout", r"采样间隔 101\.0 ms"),
    ],
)
def test_failed_pre_send_check_stops_before_first_arm_command(slow_tick, fault, reason):
    rig = slow_tick
    commands = rig.link.commands.copy()
    if fault == "master":
        rig.master.msg.mode = "width"
    elif fault == "follower":
        rig.link.reg[62] = 135
    rig.left.clock.sleep(0.0728 if fault == "timeout" else 0.0196)
    with pytest.raises(RuntimeError, match=reason) as error:
        rig.pair.step()
    assert any("本轮未下发关节目标" in note for note in error.value.__notes__)
    assert not rig.left.sent and not rig.right.sent
    assert rig.link.closed and not rig.link.reg[40] and rig.link.commands == commands
    assert not rig.pair.ready and rig.pair.gripper_snapshot is None
    rig.master.move_gripper_deg.assert_not_called()


def test_true_timeout_after_pre_send_sample_still_releases(slow_tick, monkeypatch):
    rig = slow_tick
    clock = rig.left.clock
    send = rig.left.move_mit

    def delayed_send(**command):
        if command["joint_index"] == 1:
            clock.sleep(0.101)
        send(**command)

    monkeypatch.setattr(rig.left, "move_mit", delayed_send)
    clock.sleep(0.0196)
    with pytest.raises(RuntimeError, match=r"采样间隔 101\.0 ms"):
        rig.pair.step()
    assert rig.link.closed and not rig.link.reg[40]
    assert not rig.pair.ready and rig.pair.gripper_snapshot is None
    rig.master.move_gripper_deg.assert_not_called()


def test_gripper_timeout_identifies_slow_arm_phase(rig, monkeypatch):
    pair = rig.pair
    clock = rig.left.clock
    pair.open()
    pair.prepare_shadow()
    pair.step()
    send = rig.left.move_mit

    def delayed_send(**command):
        if command["joint_index"] == 1:
            clock.sleep(0.059)
        send(**command)

    monkeypatch.setattr(rig.left, "move_mit", delayed_send)
    # 观察模式不增加采样，模拟左臂发送阻塞以核对诊断分段。
    clock.sleep(0.0434)
    with pytest.raises(RuntimeError, match=r"采样间隔 102\.4 ms") as error:
        pair.step()
    details = " ".join(error.value.__notes__)
    assert "关节读写 59.0 ms" in details
    assert "左臂发送 59.0 ms，右臂发送 0.0 ms" in details
    assert rig.links[0].closed and pair.gripper_snapshot is None


@pytest.mark.parametrize("fault", ["master", "follower"])
def test_gripper_failure_clears_snapshot_and_stops_both_arms(rig, fault):
    pair = rig.pair
    pair.open()
    pair.prepare_shadow()
    pair.step()
    assert pair.gripper_snapshot is not None
    if fault == "master":
        rig.master.msg.mode = "width"
    else:
        rig.links[0].error = True
    rig.left.clock.sleep(0.04)
    with pytest.raises(RuntimeError, match="夹爪"):
        pair.step()
    assert rig.links[0].closed and pair.gripper_snapshot is None
    sent = len(rig.left.sent), len(rig.right.sent)
    with pytest.raises(RuntimeError):
        pair.step()
    assert sent == (len(rig.left.sent), len(rig.right.sent))
