"""双臂与夹爪联调，仅替换 SDK、串口和时钟。"""

import json
import math
import os
from pathlib import Path
from threading import Event
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest
from test_gripper_2080 import _CONFIG, _DISABLE, _READ_ENABLE, _READ_STATE, ManagedLink
from test_gripper_shadow import Link, Robot

from vla_datacenter.configs import get_arms
from vla_datacenter.drivers.arm import control, nero
from vla_datacenter.drivers.gripper import agx, st3215
from vla_datacenter.runtime import gripper_manager, grippers, home_gripper, motion


@pytest.fixture
def rig(robot, monkeypatch, tmp_path, make_motion_pair):
    clock = robot.clock
    for module in (motion, agx, grippers, home_gripper):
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
    pair = make_motion_pair()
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


def test_shadow_follows_through_slow_gripper_pressure_release(managed):
    rig = managed
    pair, link, clock = rig.pair, rig.link, rig.left.clock

    def tick(angle, position, load):
        rig.master.msg.value = angle
        link.set_word(56, position)
        link.set_word(67, position)
        link.set_word(60, load)
        # 每个 50 Hz 周期都改变右臂 J1，确认两臂没有因等夹爪而停发。
        rig.right.angles[0] += 0.001
        before = len(rig.left.sent), len(rig.right.sent)
        clock.sleep(0.02)
        pair.step()
        assert pair.ready and link.reg[40]
        assert rig.left.angles == pytest.approx(rig.right.angles)
        assert (len(rig.left.sent), len(rig.right.sent)) == (
            before[0] + 7,
            before[1] + 7,
        )
        sample = pair.gripper_snapshot
        assert sample["master_deg"] == angle and sample["follower_count"] == position
        return sample

    # 先从全开空载闭合，再模拟薄物体带载压缩，实测落后于加压目标。
    for _ in range(80):
        tick(19.5, link.commands[-1], 0)
        if link.commands[-1] == 1931:
            break
    assert link.commands[-1] == 1931
    for _ in range(130):
        tick(19.5, min(1931, link.commands[-1] + 10), 85)
        if link.commands[-1] == 1780:
            break
    sample = tick(19.5, 1790, 85)
    assert sample["follower_goal"] == 1780 and sample["follower_torque_limit"] == 400

    sample = tick(25.671, 1790, 16)
    assert sample["follower_torque_limit"] == 200
    assert link.commands[-1] == 1931 and link.profiles[-1] == (5, 0, 100)
    writes = link.writes
    # 撤压初期 160 ms 只抖动一格，速度为零。随后手柄再次捏合也不能恢复加压。
    link.set_word(58, 0)
    for position in (1790, 1791, 1790, 1791, 1791, 1791, 1791, 1791):
        tick(25.671, position, 16)
    link.set_word(58, 100)
    for position in range(1793, 1928, 2):
        tick(19 if position < 1850 else 24.26, position, 0)
    assert link.writes == writes

    # 回到正常行程后只采用手柄最新开度，不能重放之前的松手或深捏。
    link.set_word(58, 0)
    for _ in range(2):
        sample = tick(24.26, 1931, 0)
    assert sample["follower_torque_limit"] == 200
    assert link.commands[-2:] == [1931, 1944]
    assert len(link.writes) == len(writes) + 1
    pair.finish_shadow()
    assert link.closed and not link.reg[40]


_RELEASE = [_DISABLE, _READ_ENABLE, _READ_ENABLE]


def _home_and_open(rig, angle, *, resume=False):
    """卸力后模拟负载消失。直到双臂到位，夹爪只应收到卸力和确认。"""
    link, arms = rig.link, (rig.left, rig.right)
    before, count = len(link.requests), len(link.commands)
    initial = [len(arm.sent) for arm in arms]
    reached = [math.radians(angle)] + [0.0] * 6
    writes_at = []
    write = link.write
    link.set_word(60, 80)

    def replay(request):
        packet = request[4:-1]
        assert not link.closed and not rig.pair.ready
        if len(link.requests) < before + len(_RELEASE):
            assert [len(arm.sent) for arm in arms] == initial
        else:
            for arm in arms:
                assert arm.angles == pytest.approx(reached)
        size = write(request)
        if packet == _DISABLE:
            link.set_word(60, 0)
        elif packet[:2] == bytes((3, 41)):
            writes_at.append([len(arm.sent) for arm in arms])
            link.set_word(56, link.commands[-1])
            link.set_word(67, link.commands[-1])
        return size

    with patch.object(link, "write", replay):
        rig.pair.home([angle] + [0.0] * 6, [0.0] * 7, Event(), resume_shadow=resume)
    packets = link.packets[before:]
    goals = link.commands[count:]
    assert packets[:4] == [*_RELEASE, _READ_STATE]
    assert packets[-3:] == _RELEASE and not link.reg[40]
    assert goals[-1] == 2699
    assert all(0 < b - a <= 8 for a, b in zip(goals, goals[1:]))
    assert link.profiles[count:] == [(5, 0, 100)] * len(goals)
    # 每两条开度指令之间，双臂都应收到完整的新一轮持位目标。
    for first, last in zip(writes_at, writes_at[1:]):
        for arm, i, j in zip(arms, first, last, strict=True):
            targets = arm.sent[i:j]
            assert len(targets) >= 7 and len(targets) % 7 == 0
            assert [c["p_des"] for c in targets] == pytest.approx(
                reached * (len(targets) // 7)
            )
    return goals


@pytest.mark.parametrize("enabled", [0, 1])
@pytest.mark.parametrize("angle", [0.0, 4.0])
def test_standalone_home_opens_left_only_after_arrival(
    configured, monkeypatch, enabled, angle
):
    rig = configured
    factory = Mock(side_effect=AssertionError("独立回位不能连接主夹爪"))
    monkeypatch.setattr(gripper_manager, "create_gripper_pair", factory)
    rig.link.reg[40] = enabled
    rig.master.msg.value = 12
    goals = _home_and_open(rig, angle)
    assert goals[0] == 2278 and rig.link.closed
    assert rig.pair.gripper_snapshot is None
    assert (
        rig.left.angles[0] == rig.right.angles[0] == pytest.approx(math.radians(angle))
    )
    rig.serial.assert_called_once()
    factory.assert_not_called()
    rig.right.init_effector.assert_not_called()
    rig.master.move_gripper_deg.assert_not_called()


def test_home_after_deep_grip_only_moves_outward_from_released_position(configured):
    rig = configured
    # 2080 卸力后 RAM 42 保留深捏目标，实测和原位反馈均已回到 2181。
    rig.link.set_word(42, 1780)
    rig.link.set_word(56, 2181)
    rig.link.set_word(67, 2181)
    rig.link.reg[63] = 33
    goals = _home_and_open(rig, 0.0)
    assert goals[0] == 2181 and min(goals) == 2181
    assert rig.link.closed and not rig.link.reg[40]
    rig.right.init_effector.assert_not_called()


def test_managed_without_auto_open_only_releases(configured):
    rig = configured
    config = json.loads(_CONFIG.read_text())
    config.pop("squeeze")
    config.pop("open_on_start")
    Path(os.environ["VLA_GRIPPER_CONFIG"]).write_text(json.dumps(config))
    rig.link.reg[40] = 1
    rig.pair.home([4.0] + [0.0] * 6, [0.0] * 7, Event())
    assert rig.link.packets == _RELEASE and rig.link.closed and not rig.link.reg[40]
    rig.right.init_effector.assert_not_called()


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


def test_missed_arm_goal_prevents_gripper_opening(configured):
    rig = configured
    # 右臂保持在零位。4° 偏差未触发 5° 跟踪保护，但已超过 HOME 到位容差。
    rig.right.move_mit = type(rig.right).move_mit.__get__(rig.right)
    with pytest.raises(RuntimeError, match="未到达目标位置"):
        rig.pair.home([4.0] + [0.0] * 6, [0.0] * 7, Event())
    assert rig.link.closed and rig.link.packets == _RELEASE
    rig.right.init_effector.assert_not_called()


@pytest.mark.parametrize(
    ("fault", "reason"),
    [
        ("cancel", "取消"),
        ("stuck", "未跟上"),
        ("drift", "偏离 HOME"),
        ("lost", "控制锁"),
    ],
)
def test_failure_during_post_home_opening_stops_and_releases(configured, fault, reason):
    rig = configured
    link, stop = rig.link, Event()
    interrupted = []

    def interrupt():
        if len(link.commands) != 2:
            return
        assert (
            rig.left.angles[0] == rig.right.angles[0] == pytest.approx(math.radians(4))
        )
        if fault == "cancel":
            stop.set()
        elif fault == "drift":
            rig.right.angles[0] -= math.radians(3.5)
        elif fault == "lost":
            control._lock_path(get_arms()["right"].channel).unlink()
        interrupted.append((len(rig.left.sent), len(rig.right.sent)))

    link.after_position = interrupt
    with pytest.raises(RuntimeError, match=reason):
        rig.pair.home([4.0] + [0.0] * 6, [0.0] * 7, stop)
    assert link.commands == [2278, 2286]
    assert link.closed and link.packets[-3:] == _RELEASE and not link.reg[40]
    if fault in ("cancel", "lost"):
        assert interrupted == [(len(rig.left.sent), len(rig.right.sent))]
    assert not rig.pair.ready and rig.pair.gripper_snapshot is None
    rig.right.init_effector.assert_not_called()


def test_shadow_home_disables_without_preflight_on_existing_connection(managed):
    rig = managed
    rig.master.msg.value = 54
    rig.left.clock.sleep(0.04)
    rig.pair.step()
    assert rig.link.commands[-1] == 2667
    rig.link.set_word(56, 2667)
    rig.link.set_word(67, 2667)
    rig.left.clock.sleep(0.04)
    rig.master.move_gripper_deg.reset_mock()
    rig.master.get_gripper_status = Mock(return_value=None)
    goals = _home_and_open(rig, 4.0, resume=True)
    assert rig.left.angles[0] == rig.right.angles[0] == pytest.approx(math.radians(4))
    assert goals == [2667, 2675, 2683, 2691, 2699]
    rig.master.get_gripper_status.assert_not_called()
    rig.master.move_gripper_deg.assert_not_called()
    assert not rig.link.closed and not rig.link.reg[40]
    assert not rig.pair.ready and rig.pair.gripper_snapshot is None
    rig.serial.assert_called_once()
    rig.right.init_effector.assert_called_once_with("agx_gripper")
    # 恢复标记不预读右端。直到下一轮影子采样才会发现反馈缺失。
    before = len(rig.link.requests)
    with pytest.raises(RuntimeError, match="主夹爪反馈缺失"):
        rig.pair.step()
    rig.master.get_gripper_status.assert_called_once()
    assert rig.link.packets[before:] == [_READ_STATE]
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
    rig.master.get_gripper_status = Mock(wraps=rig.master.get_gripper_status)
    springs = rig.master.move_gripper_deg.call_count
    assert springs > 0
    clock.sleep(0.04)
    assert _home_and_open(rig, 4.0, resume=True) == [2699]
    assert not link.closed and not pair.ready
    rig.master.get_gripper_status.assert_not_called()
    # 卸力后实测开度有变化，恢复时必须重新采样并完成夹爪匹配。
    link.set_word(56, 2667)
    link.set_word(67, 2667)
    before = len(link.commands)
    for _ in range(125):
        pair.step()
        assert not pair.ready and not link.reg[40]
        clock.sleep(0.04)
    assert rig.master.move_gripper_deg.call_count == springs
    clock.sleep(0.01)
    for goal in (2667, 2675, 2683, 2691, 2699):
        pair.step()
        assert not pair.ready and link.reg[40] and link.commands[-1] == goal
        link.set_word(56, goal)
        link.set_word(67, goal)
        clock.sleep(0.04)
    pair.step()
    assert not pair.ready
    clock.sleep(0.04)
    pair.step()
    assert pair.ready and link.reg[40]
    assert link.commands[before:] == [2667, 2675, 2683, 2691, 2699]
    assert rig.master.move_gripper_deg.call_count == springs + 7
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


def test_shadow_holds_arms_until_two_fresh_gripper_matches(configured):
    rig = configured
    pair, link, clock = rig.pair, rig.link, rig.left.clock
    rig.master.msg.value = 30
    link.set_word(56, 2699)
    link.set_word(67, 2699)
    pair.prepare_shadow()
    for _ in range(135):
        # 即使右臂实测有轻微偏移，左臂也不得提前跟随。
        rig.right.angles[0] = math.radians(1)
        pair.step()
        assert not pair.ready and not link.writes
        assert rig.left.angles[0] == 0
        clock.sleep(0.04)
    assert pair.gripper_snapshot["follower_phase"] == "opening"
    rig.master.msg.value = 56.442
    pair.step()
    assert link.commands == [2699] and not pair.ready
    for angle, ready in [
        (56.442, False),
        (55.4, False),
        (56.442, False),
        (56.442, True),
    ]:
        rig.master.msg.value = angle
        clock.sleep(0.04)
        pair.step()
        assert pair.ready is ready
        assert rig.left.angles[0] == 0
    rig.right.angles[0] = math.radians(1)
    clock.sleep(0.04)
    pair.step()
    assert rig.left.angles[0] > 0
