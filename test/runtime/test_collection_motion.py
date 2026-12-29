"""双臂运动测试只使用模拟硬件和临时控制锁。"""

import fcntl
import math
import os
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from threading import Event
from unittest.mock import ANY, Mock, call

import pytest

from vla_datacenter.configs import ArmConfig, get_arms
from vla_datacenter.drivers.arm import ArmNotReady
from vla_datacenter.drivers.arm.nero import sdk
from vla_datacenter.runtime import resources
from vla_datacenter.runtime.arm import ArmManager
from vla_datacenter.runtime.gripper import GripperPair
from vla_datacenter.runtime.gripper import manager as gripper_manager
from vla_datacenter.runtime.motion import MotionPair, home, shadow
from vla_datacenter.runtime.motion import control as motion_control
from vla_datacenter.types.nero import WORK_LIMITS_DEG
from vla_datacenter.utils import control_lock as control
from vla_datacenter.utils.control_lock import ArmBusy

from ..arm.test_nero_virtual import _controller

CHANNELS = {side: arm.channel for side, arm in get_arms().items()}
GOAL = [7.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
VIA = [0.0, 4.0, 0.0, 0.0, 0.0, 0.0, 0.0]


@pytest.fixture(autouse=True)
def gripper(monkeypatch):
    monkeypatch.delenv("VLA_GRIPPER_CONFIG", raising=False)
    stub = Mock(return_value=None)
    monkeypatch.setattr(gripper_manager, "create_gripper_pair", stub)
    return stub


@pytest.fixture
def rig(robot, monkeypatch, tmp_path, make_motion_pair):
    monkeypatch.setattr(control, "_PROC", tmp_path)
    left, right = robot, type(robot)()
    right.clock = left.clock
    left.version = "1.23"
    right.version = "1.11"
    for arm in (left, right):
        arm.status.mode_feedback = 6
        arm.angles = [0.0] * 7

        def move(*, device=arm, send=arm.move_mit, **command):
            send(**command)
            device.angles[command["joint_index"] - 1] = command["p_des"]

        arm.move_mit = move

    def create(channel, firmware):
        for name in CHANNELS.values():
            assert control.observe_control_lock(name) == (True, os.getpid())
        return left if channel == CHANNELS["left"] else right

    monkeypatch.setattr(sdk, "_create_robot", Mock(side_effect=create))
    for module in (motion_control, home, shadow):
        monkeypatch.setattr(module, "time", left.clock)
    model = Mock()
    model.torque.return_value = (0.25,) * 7
    monkeypatch.setattr(motion_control, "_gravity", lambda: model)
    pair = make_motion_pair()
    yield pair, left, right
    pair.close()
    assert not left.connected and not right.connected
    for name in CHANNELS.values():
        assert control.observe_control_lock(name) == (False, None)


def test_busy_second_lock_opens_neither_sdk(rig):
    pair, left, right = rig
    with control.control_lock(CHANNELS["right"]):
        with pytest.raises(ArmBusy):
            pair.open()
        sdk._create_robot.assert_not_called()
        assert control.observe_control_lock(CHANNELS["left"]) == (False, None)
    assert not left.sent and not right.sent


def test_injected_managers_create_devices_only_after_reservation(rig):
    manager = ArmManager(resources.ResourceManager())
    arms = Mock(wraps=manager, configs=manager.configs)
    grippers = Mock(wraps=gripper_manager.GripperManager())
    pair = MotionPair(arms=arms, grippers=grippers)
    try:
        pair.reserve()
        arms.create_driver.assert_not_called()
        pair.open()
        assert arms.create_driver.call_args_list == [
            call(side) for side in arms.configs
        ]
        grippers.open_home_release.assert_not_called()
        pair.home(GOAL, VIA, Event())
        grippers.open_home_release.assert_called_once()
        grippers.create_pair.assert_not_called()
        pair.prepare_shadow()
        grippers.create_pair.assert_called_once_with(pair._arms["right"], pair.verify)
    finally:
        pair.close()


def test_auto_mode_must_be_disabled_on_both_before_targets(rig):
    pair, left, right = rig
    right.set_auto_set_motion_mode_enabled = Mock()
    with pytest.raises(ArmNotReady, match="SDK 自动模式切换未关闭"):
        pair.open()
    assert not left.auto_mit and right.auto_mit
    assert not left.connected and not right.connected
    assert not left.sent and not right.sent


def test_collection_rejects_unexpected_sdk_mode_frame(rig):
    pair, left, right = rig
    send = left.send_bus.send = Mock()
    pair.open()
    with pytest.raises(ArmNotReady, match="禁止发送模式切换"):
        left.send_bus.send(Mock(arbitration_id=0x151))
    send.assert_not_called()
    with pytest.raises(ArmNotReady, match="丢帧"):
        pair.home(GOAL, VIA, Event())
    assert not left.sent and not right.sent


@pytest.mark.parametrize(
    "fault", ["firmware", "moving", "disabled", "estop", "stale", "bad_group"]
)
def test_both_checked_before_any_motion(rig, fault):
    pair, left, right = rig
    if fault == "firmware":
        right.version = "1.99"
    elif fault == "moving":
        original = right.get_joint_angles

        def movement():
            right.angles[0] += 0.02
            return original()

        right.get_joint_angles = movement
    elif fault == "disabled":
        right.foc[4] = 0
    elif fault == "estop":
        right.status.arm_status = 1
    elif fault == "stale":
        left.group_delay = 1
    else:
        right.angles.pop()
    with pytest.raises(ArmNotReady):
        pair.open()
    assert not left.connected and not right.connected
    assert not left.sent and not right.sent


def test_busy_control_loop_only_serves_fresh_paired_feedback(rig):
    pair, left, right = rig
    pair.open()
    readings = pair.feedback_snapshot()
    with ThreadPoolExecutor(1) as pool, pair._lock:
        assert pool.submit(pair.feedback_snapshot).result(timeout=1) == readings
        left.clock.sleep(0.151)
        with pytest.raises(ArmNotReady, match="暂无新鲜双臂快照"):
            pool.submit(pair.feedback_snapshot).result(timeout=1)
    assert not left.sent and not right.sent


def test_fault_during_cached_read_invalidates_snapshot(rig, monkeypatch):
    pair, _, _ = rig
    pair.open()
    readings = pair.feedback_snapshot()

    def fail_during_read():
        pair._fault = True
        return readings

    monkeypatch.setattr(pair._control, "cached_samples", fail_during_read)
    with ThreadPoolExecutor(1) as pool, pair._lock:
        with pytest.raises(ArmNotReady, match="暂无新鲜双臂快照"):
            pool.submit(pair.feedback_snapshot).result(timeout=1)


def test_configured_firmware_snapshot_and_smooth_home(rig, gripper):
    pair, left, right = rig
    pair.open()
    assert not left.sent and not right.sent
    assert [call.args for call in sdk._create_robot.call_args_list] == [
        (CHANNELS["left"], "v121"),
        (CHANNELS["right"], "v111"),
    ]
    right.angles[0] = 0.01
    assert pair.snapshot()["right"][0] == 0.01
    right.angles[0] = 0
    pair.home(GOAL, VIA, Event())
    for arm in [left, right]:
        joint1 = [c["p_des"] for c in arm.sent[0::7]]
        joint2 = [c["p_des"] for c in arm.sent[1::7]]
        assert max(joint2) == pytest.approx(math.radians(4))
        assert joint1[joint2.index(max(joint2))] == 0
        assert joint1[-1] == pytest.approx(math.radians(7))
        assert (
            max(abs(a - b) for a, b in zip(joint1, joint1[1:])) <= math.radians(15) / 50
        )
        assert all(c["kp"] == 10 and c["kd"] == 0.8 for c in arm.sent)
    assert left.sent == right.sent
    count = len(left.sent)
    pair.home(GOAL, VIA, Event())
    assert len(left.sent) == count
    gripper.assert_not_called()
    pair.close()
    pair.close()


@pytest.mark.parametrize(
    "target", [[0] * 6, [float("nan")] * 7, [0, 0, 0, 0, 0, 52, 0]]
)
def test_validate_both_waypoints_before_commands(rig, target):
    pair, left, right = rig
    pair.open()
    with pytest.raises(ArmNotReady):
        pair.home(target, VIA, Event())
    assert not left.sent and not right.sent


def _j4(degrees):
    return [0.0, 0.0, 0.0, degrees, 0.0, 0.0, 0.0]


@pytest.fixture
def margin_rig(rig):
    pair, left, right = rig
    for device in (left, right):
        config = device.get_config()
        # 放宽虚拟 SDK 的 ±1.5 rad，令 J4 由现场原始限位和工作余量约束。
        config["joint_limits"]["joint4"] = (-3.0, 3.0)
        device.get_config = Mock(return_value=config)
    left.status.mode_feedback = left.status.motion_status = 1
    left.angles[3] = math.radians(122.161)
    right.angles[3] = math.radians(121)
    return pair, left, right


@pytest.mark.parametrize(
    "start,goal,via",
    [(122.161, 120, False), (122.161, 110.23, True), (121.05, 121, False)],
)
def test_standalone_home_retreats_smoothly_from_j4_margin(margin_rig, start, goal, via):
    pair, left, _ = margin_rig
    left.angles[3] = math.radians(start)
    pair.open()
    pair.home(_j4(goal), _j4(109.45), Event())
    targets = [msg["p_des"] for msg in left.sent[3::7]]
    assert targets[0] == targets[1] == math.radians(start)
    boundary = math.radians(121)
    first_inside = next(i for i, target in enumerate(targets) if target <= boundary)
    assert any(boundary < q < targets[0] for q in targets[:first_inside])
    assert all(a >= b for a, b in zip(targets[:first_inside], targets[1:]))
    assert max(targets[first_inside:]) <= boundary
    assert (
        max(abs(a - b) for a, b in zip(targets, targets[1:]))
        <= math.radians(0.3) + 1e-12
    )
    assert min(targets) == pytest.approx(math.radians(109.45 if via else goal))
    assert targets[-1] == left.angles[3] == pytest.approx(math.radians(goal))


@pytest.mark.parametrize("action", ["shadow", "goal", "via", "outside"])
def test_j4_margin_exception_only_allows_standalone_home_start(margin_rig, action):
    pair, left, right = margin_rig
    if action == "outside":
        left.angles[3] = math.radians(123.01)
        with pytest.raises(ArmNotReady, match="越界"):
            pair.open()
    else:
        pair.open()
        with pytest.raises(ArmNotReady, match="限位"):
            if action == "shadow":
                pair.prepare_shadow()
            else:
                goal = 121.1 if action == "goal" else 120
                via = 121.1 if action == "via" else 110
                pair.home(_j4(goal), _j4(via), Event())
    assert not left.sent and not right.sent


def test_home_rejects_actual_j4_stuck_in_margin_despite_small_tracking_error(
    margin_rig,
):
    pair, left, _ = margin_rig
    left.move_mit = type(left).move_mit.__get__(left)
    pair.open()
    with pytest.raises(ArmNotReady):
        pair.home(_j4(120), _j4(110), Event())
    assert left.sent[-4]["p_des"] == pytest.approx(math.radians(120))
    assert left.angles[3] == math.radians(122.161)


def test_stuck_and_tracking_failures(rig):
    pair, left, right = rig
    right.move_mit = type(right).move_mit.__get__(right)
    pair.open()
    with pytest.raises(ArmNotReady, match="未到达"):
        pair.home(GOAL, VIA, Event())
    assert not any(x["p_des"] for x in left.sent[0::7])


def test_shadow_tracking_accepts_ten_degrees_and_stops_above_it(rig):
    pair, left, right = rig
    pair.open()
    pair.prepare_shadow()
    left.clock.sleep(0.02)
    left.angles[1] = math.radians(10)
    pair.step()

    sent = len(left.sent), len(right.sent)
    left.clock.sleep(0.02)
    left.angles[1] = math.radians(10.01)
    with pytest.raises(ArmNotReady, match="跟踪偏差超过 10°"):
        pair.step()
    assert (len(left.sent), len(right.sent)) == sent


def test_cancel_mid_cycle(rig):
    pair, left, right = rig
    pair.open()
    stop = Event()
    send = left.move_mit

    def cancel(**cmd):
        send(**cmd)
        stop.set()

    left.move_mit = cancel
    with pytest.raises(ArmNotReady, match="取消"):
        pair.home(GOAL, VIA, stop)
    assert len(left.sent) == 1 and not right.sent


def test_fault_or_drop_stops_without_more_frames(rig):
    pair, left, right = rig
    pair.open()
    send = left.move_mit

    def fail(**cmd):
        send(**cmd)
        left.send_bus.failed = True

    left.move_mit = fail
    with pytest.raises(ArmNotReady, match="丢帧"):
        pair.home(GOAL, VIA, Event())
    assert len(left.sent) == 1 and not right.sent


@pytest.mark.parametrize("fault", ["removed", "unlocked"])
def test_loss_of_either_lock_stops_both(rig, fault):
    pair, left, right = rig
    pair.open()
    pair.prepare_shadow()
    count = len(left.sent), len(right.sent)
    if fault == "removed":
        control._lock_path(CHANNELS["right"]).unlink()
    else:
        fcntl.flock(pair._leases[0].descriptor, fcntl.LOCK_UN)
    with pytest.raises(ArmBusy):
        pair.step()
    assert count == (len(left.sent), len(right.sent))


@pytest.mark.parametrize("phase", ["open", "home", "shadow"])
@pytest.mark.parametrize("side,reason", [("left", "CAN"), ("right", "右臂反馈 MOVE_J")])
def test_reject_web_left_or_move_j_right_before_targets(rig, phase, side, reason):
    pair, left, right = rig
    if phase != "open":
        pair.open()
    left.status.mode_feedback = 1
    if side == "left":
        left.status.ctrl_mode = 3
    else:
        right.status.mode_feedback = 1
    with pytest.raises(ArmNotReady, match=reason):
        if phase == "open":
            pair.open()
        elif phase == "home":
            pair.home(GOAL, VIA, Event())
        else:
            pair.prepare_shadow()
    assert not left.sent and not right.sent and not pair.ready


def test_mode_loss_during_initial_confirmation_stops_both(rig):
    pair, left, right = rig
    left.status.mode_feedback = 1
    pair.open()
    send = right.move_mit

    def drop(**command):
        send(**command)
        if command["joint_index"] == 7:
            right.status.mode_feedback = 1

    right.move_mit = drop
    with pytest.raises(ArmNotReady, match="右臂反馈 MOVE_J"):
        pair.prepare_shadow()
    assert not left.auto_mit and not right.auto_mit
    assert len(left.sent) == len(right.sent) == 7
    assert not any(c["t_ff"] for c in right.sent)
    assert not pair.ready


@pytest.mark.parametrize(
    "side,reason",
    [
        ("left", "左臂无新状态（上次 MOVE_J），右臂已确认"),
        ("right", "左臂已确认，右臂无新状态（上次 MOVE_MIT）"),
    ],
)
def test_old_sample_does_not_count_as_confirmation(rig, monkeypatch, side, reason):
    pair, left, right = rig
    left.status.mode_feedback = 1
    device = left if side == "left" else right
    read = device.get_arm_status
    frozen = None

    def old_status():
        nonlocal frozen
        if not device.sent:
            return read()
        if frozen is None:
            frozen = read()
            frozen.timestamp -= 0.02
        return frozen

    monkeypatch.setattr(device, "get_arm_status", old_status)
    pair.open()
    with pytest.raises(ArmNotReady, match=reason):
        pair.prepare_shadow()
    assert not pair.ready
    assert not any(c["t_ff"] for c in right.sent)


def test_alignment_before_shadow(rig):
    pair, left, right = rig
    right.angles[0] = math.radians(4)
    pair.open()
    with pytest.raises(ArmNotReady, match="运动后跟随误差大于 3°，请回 HOME 校正"):
        pair.prepare_shadow()
    assert not left.sent and not right.sent


def test_gravity_ramp_rate_limit_and_hold(rig):
    pair, left, right = rig
    pair.open()
    pair.prepare_shadow()
    assert left.sent[0]["p_des"] == right.sent[0]["p_des"] == 0
    for _ in range(252):
        left.clock.sleep(0.02)
        pair.step()
    assert pair.ready
    assert right.sent[-1]["kp"] == pytest.approx(1.5)
    assert right.sent[-1]["t_ff"] == 0.25
    assert all(c["kp"] > 0 and c["kd"] > 0 for c in right.sent)
    right.angles[0] = 0.03
    left.clock.sleep(0.02)
    pair.step()
    assert right.angles[0] == 0.03
    assert left.angles[0] == pytest.approx(0.02)
    pair.finish_shadow()
    assert not pair.ready
    assert right.sent[-1]["kp"] == 10 and right.sent[-1]["kd"] == 0.8
    assert right.sent[-1]["t_ff"] == 0.25
    offset = len(right.sent)
    pair.home(GOAL, VIA, Event())
    pair.prepare_shadow()
    assert all(c["t_ff"] == 0.25 for c in right.sent[offset:])
    assert pair.snapshot()["left"][0] == pytest.approx(math.radians(7))


@pytest.mark.parametrize(
    "failure", ["timeout", "stale", "overspeed", "mit", "disabled"]
)
def test_stop_without_fault_recovery_commands(rig, failure):
    pair, left, right = rig
    pair.open()
    pair.prepare_shadow()
    count = len(left.sent), len(right.sent)
    left.clock.sleep(0.02)
    if failure == "timeout":
        left.clock.sleep(0.2)
    elif failure == "stale":
        right.group_delay = 0.25
    elif failure == "overspeed":
        right.angles[0] += 0.1
    elif failure == "mit":
        right.status.mode_feedback = 1
    else:
        right.foc[1] = 0
    with pytest.raises(ArmNotReady):
        pair.step()
    with pytest.raises(ArmNotReady):
        pair.finish_shadow()
    assert (len(left.sent), len(right.sent)) == count


def _old_controller(tmp_path, name):
    entry = tmp_path / "1234567"
    entry.mkdir(exist_ok=True)
    (entry / "comm").write_text("python3")
    (entry / "cmdline").write_bytes(b"/bin/python3\0-u\0/old/" + name.encode() + b"\0")


@pytest.mark.parametrize("name", ["zerog.py", "bringup_hold.py", "gripper_master.py"])
def test_conflict_checked_under_both_locks_before_sdk(rig, tmp_path, monkeypatch, name):
    pair, left, right = rig
    scan = control.check_old_controllers

    def check():
        for channel in CHANNELS.values():
            assert control.observe_control_lock(channel) == (True, os.getpid())
        _old_controller(tmp_path, name)
        scan()

    monkeypatch.setattr(control, "check_old_controllers", check)
    with pytest.raises(ArmBusy, match=name):
        pair.open()
    sdk._create_robot.assert_not_called()
    assert not left.sent and not right.sent
    for channel in CHANNELS.values():
        assert control.observe_control_lock(channel) == (False, None)


def test_reservation_continues_until_disconnect_without_rescans(
    rig, tmp_path, monkeypatch
):
    pair, left, right = rig
    _old_controller(tmp_path, "teleop_to_lerobot.py")
    scan = Mock(wraps=control.check_old_controllers)
    monkeypatch.setattr(control, "check_old_controllers", scan)
    pair.reserve()
    scan.assert_called_once()
    sdk._create_robot.assert_not_called()
    leases = pair._leases
    for channel in CHANNELS.values():
        with pytest.raises(ArmBusy), control.control_lock(channel):
            pytest.fail("接管期间不应允许其他控制者取得锁")
    pair.open()
    assert pair._leases is leases
    pair.prepare_shadow()
    for _ in range(30):
        left.clock.sleep(0.02)
        pair.step()
    pair.finish_shadow()
    assert pair._leases is leases
    for lease in leases:
        lease.verify()
    pair.close()
    scan.assert_called_once()
    _old_controller(tmp_path, "home_arms.py")
    with pytest.raises(ArmBusy, match="home_arms"):
        pair.reserve()
    assert scan.call_count == 2


def test_initial_gravity_check_precedes_hold(rig):
    pair, left, right = rig
    motion_control._gravity().torque.return_value = (19.0,) * 7
    pair.open()
    with pytest.raises(ArmNotReady, match="重力补偿"):
        pair.prepare_shadow()
    assert not left.sent and not right.sent


def test_group_becomes_stale_mid_cycle(rig):
    pair, left, right = rig
    pair.open()
    left.group_delay = 0.13
    send = left.move_mit

    def stall(**command):
        send(**command)
        left.clock.sleep(0.03)

    left.move_mit = stall
    with pytest.raises(ArmNotReady, match="反馈过期"):
        pair.prepare_shadow()
    assert len(left.sent) == 1 and not right.sent


def test_gripper_reuses_right_sdk_and_lifecycle(rig, gripper):
    pair, left, right = rig
    device = Mock()
    device.step.return_value = {"width": 0.4}
    gripper.return_value = device
    pair.open()
    pair.prepare_shadow()
    assert pair.gripper_snapshot is None
    pair.step()
    assert pair.gripper_snapshot == {"width": 0.4}
    count = len(left.sent), len(right.sent)
    with pytest.raises(ArmNotReady, match="影子模式与回位确认不符"):
        pair.home(GOAL, VIA, Event())
    with pytest.raises(ArmNotReady, match="尚未就绪"):
        pair.home(GOAL, VIA, Event(), resume_shadow=True)
    assert count == (len(left.sent), len(right.sent))
    assert pair.gripper_snapshot == {"width": 0.4}
    device.close.assert_not_called()
    left.clock.sleep(0.02)
    pair.step()
    device.open.assert_called_once()
    gripper.assert_called_once_with(pair._arms["right"], pair.verify)
    _, check = gripper.call_args.args
    check()
    pair.close()
    device.close.assert_called_once()
    with pytest.raises(ArmNotReady):
        check()


def _ready_shadow(pair, clock):
    pair.open()
    pair.prepare_shadow()
    for _ in range(51):
        clock.sleep(0.1)
        pair.step()
    assert pair.ready


def test_left_move_j_can_home_and_follow_without_mode_change(rig):
    pair, left, right = rig
    # 左臂即使持续上报 J 和未到位，也要由实测角度验证回位、跟随和恢复。
    left.status.mode_feedback = 1
    left.status.motion_status = 1
    pair.open()
    pair.home(GOAL, VIA, Event())
    assert left.angles == pytest.approx(tuple(map(math.radians, GOAL)))
    assert left.sent == right.sent
    pair.prepare_shadow()
    for _ in range(51):
        left.clock.sleep(0.1)
        pair.step()
    assert pair.ready
    right.angles[0] += 0.01
    left.clock.sleep(0.02)
    pair.step()
    assert left.angles[0] == pytest.approx(math.radians(GOAL[0]) + 0.01)
    pair.home(GOAL, VIA, Event(), resume_shadow=True)
    assert left.angles == pytest.approx(tuple(map(math.radians, GOAL)))
    pair.step()
    assert pair.feedback_snapshot()["left"].mode_feedback == "MOVE_J"
    assert not left.auto_mit and not right.auto_mit
    pair.finish_shadow()


@pytest.mark.parametrize("auto_open", [False, True])
def test_shadow_home_preserves_holds_and_gravity_without_reopening(
    rig, gripper, auto_open
):
    pair, left, right = rig
    device = Mock(spec=GripperPair, ready=True)
    device.step.return_value = {"width": 0.4}
    gripper.return_value = device
    _ready_shadow(pair, left.clock)
    leases = pair._leases
    device.reset_mock()
    first = len(right.sent)
    prior = right.sent[-7:]
    # 模拟右臂存在微小静态误差。回刚首帧不应重置目标。
    right.angles[0] += 0.002
    times = []
    move = right.move_mit
    pair._shadow._restore_hold = Mock(wraps=pair._shadow._restore_hold)
    opening_steps = []
    goal = tuple(map(math.radians, GOAL))

    def open_step(check):
        check()
        assert not pair.ready
        device.resume_after_home.assert_not_called()
        for arm in (left, right):
            assert arm.angles == pytest.approx(goal)
            assert [cmd["p_des"] for cmd in arm.sent[-7:]] == pytest.approx(goal)
        assert all(cmd["kp"] == 10 and cmd["kd"] == 0.8 for cmd in right.sent[-7:])
        opening_steps.append((len(left.sent), len(right.sent)))
        return len(opening_steps) >= 3

    reset = Mock()
    reset.step.side_effect = open_step
    device.pause_for_home.return_value = reset if auto_open else None

    def send(**cmd):
        device.pause_for_home.assert_called_once()
        if cmd["joint_index"] == 1:
            times.append(left.clock.monotonic())
        move(**cmd)

    def resume():
        assert len(opening_steps) == (3 if auto_open else 0)
        for arm in (right, left):
            assert arm.angles == pytest.approx(goal)

    right.move_mit = send
    device.resume_after_home.side_effect = resume
    stop = Event()
    pair.home(GOAL, VIA, stop, resume_shadow=True)
    assert not pair.ready and pair.gripper_snapshot is None
    assert device.method_calls == [
        call.drain(ANY),
        call.pause_for_home(),
        call.resume_after_home(),
    ]
    for a, b in zip(opening_steps, opening_steps[1:]):
        assert b == (a[0] + 7, a[1] + 7)
    pair._shadow._restore_hold.assert_called_once()
    gripper.assert_called_once()
    assert pair._leases is leases and sdk._create_robot.call_count == 2
    assert max(b - a for a, b in zip(times, times[1:])) <= 0.021
    sent = right.sent[first:]
    assert [c["p_des"] for c in sent[:7]] == [c["p_des"] for c in prior]
    assert sent[0]["kp"] < 1.51 and sent[-1]["kp"] == 10
    assert max(c["p_des"] for c in sent[1::7]) == pytest.approx(math.radians(4))
    for arm in (right, left):
        assert arm.angles == pytest.approx(tuple(map(math.radians, GOAL)))
    for _ in range(51):
        left.clock.sleep(0.1)
        pair.step()
    assert pair.ready and pair.gripper_snapshot == {"width": 0.4}
    assert all(c["t_ff"] == 0.25 for c in right.sent[first:])
    pair.finish_shadow()
    device.close.assert_called_once()


@pytest.mark.parametrize(
    ("fault", "message"),
    [
        ("pause", "卸力"),
        ("left", "控制锁"),
        ("right", "控制锁"),
        ("cancel", "取消"),
        ("timeout", "周期超时"),
    ],
)
def test_shadow_home_rechecks_after_gripper_release(rig, gripper, fault, message):
    pair, left, right = rig
    device = Mock(spec=GripperPair, ready=True)
    device.step.return_value = {}
    gripper.return_value = device
    _ready_shadow(pair, left.clock)
    device.reset_mock()
    count = len(left.sent)
    stop = Event()

    def interrupt():
        if fault == "pause":
            raise RuntimeError("无法确认卸力")
        if fault == "cancel":
            stop.set()
        elif fault == "timeout":
            left.clock.sleep(0.151)
        else:
            lease = next(x for x in pair._leases if x.channel == CHANNELS[fault])
            fcntl.flock(lease.descriptor, fcntl.LOCK_UN)

    device.pause_for_home.return_value = None
    device.pause_for_home.side_effect = interrupt
    with pytest.raises(RuntimeError, match=message):
        pair.home(GOAL, VIA, stop, resume_shadow=True)
    assert device.method_calls == [
        call.drain(ANY),
        call.pause_for_home(),
        call.close(release=False),
    ]
    assert not pair.ready and pair.gripper_snapshot is None
    with pytest.raises(ArmNotReady):
        pair.step()
    assert len(left.sent) == len(right.sent) == count


@pytest.mark.parametrize(
    ("fault", "message"),
    [("cancel", "取消"), ("lock", "控制锁"), ("timeout", "周期超时")],
)
def test_shadow_home_checks_stop_and_locks_after_last_open_step(
    rig, gripper, fault, message
):
    pair, left, right = rig
    device = Mock(spec=GripperPair, ready=True)
    device.step.return_value = {}
    gripper.return_value = device
    _ready_shadow(pair, left.clock)
    stop = Event()
    interrupted = []

    def finish(check):
        check()
        interrupted.append((len(left.sent), len(right.sent)))
        if fault == "cancel":
            stop.set()
        elif fault == "timeout":
            left.clock.sleep(0.151)
        else:
            fcntl.flock(pair._leases[0].descriptor, fcntl.LOCK_UN)
        return True

    device.pause_for_home.return_value.step.side_effect = finish
    with pytest.raises(ArmBusy if fault == "lock" else ArmNotReady, match=message):
        pair.home(GOAL, VIA, stop, resume_shadow=True)
    assert interrupted == [(len(left.sent), len(right.sent))]
    device.resume_after_home.assert_not_called()
    device.close.assert_called_once()
    assert not pair.ready and pair.gripper_snapshot is None


def test_arm_and_gripper_cleanup_failures_both_reach_operator(rig, gripper):
    pair, left, _ = rig
    device = Mock()
    gripper.return_value = device
    pair.open()
    pair.prepare_shadow()
    device.close.side_effect = RuntimeError("无法确认左夹爪已卸力")
    left.clock.sleep(0.2)
    with pytest.raises(ArmNotReady, match="控制循环超时.*无法确认左夹爪已卸力"):
        pair.step()


@pytest.mark.parametrize("failure", ["open", "step", "lease"])
def test_gripper_closed_on_failure(rig, failure, gripper):
    pair, left, right = rig
    device = Mock()
    gripper.return_value = device
    pair.open()
    if failure == "open":
        device.open.side_effect = RuntimeError("open")
        with pytest.raises(RuntimeError, match="open"):
            pair.prepare_shadow()
        assert not left.sent and not right.sent
    else:
        pair.prepare_shadow()
        if failure == "lease":
            fcntl.flock(pair._leases[1].descriptor, fcntl.LOCK_UN)
        else:
            device.step.side_effect = RuntimeError("step")
        with pytest.raises(RuntimeError):
            pair.step()
    assert pair.gripper_snapshot is None
    count = len(left.sent), len(right.sent)
    with pytest.raises(ArmNotReady):
        pair.step()
    pair.close()
    assert count == (len(left.sent), len(right.sent))
    device.close.assert_called_once()


@pytest.mark.parametrize("left_mode", [6, 1, 2], ids=["mit", "j", "unsupported-l"])
def test_dual_firmware_virtual_can(monkeypatch, tmp_path, left_mode, make_motion_pair):
    """真实 SDK 编解码，仅连接两个进程内虚拟总线。"""
    can = pytest.importorskip("can")
    from can.interfaces.virtual import VirtualBus

    configs = {
        "left": ArmConfig("sim_123", "1.23"),
        "right": ArmConfig("sim_111", "1.11"),
    }
    channels = {side: config.channel for side, config in configs.items()}
    monkeypatch.setattr(resources, "get_arms", lambda: configs)
    monkeypatch.setenv("STELLAR_LOCK_DIR", str(tmp_path))
    monkeypatch.setattr(control, "_PROC", tmp_path)
    monkeypatch.setattr(
        motion_control, "_gravity", lambda: Mock(torque=lambda q: (0.0,) * 7)
    )

    def bus(*, interface, channel, **kwargs):
        if interface != "virtual" or channel not in channels.values():
            pytest.fail("只允许虚拟总线")
        return VirtualBus(channel=channel, **kwargs)

    monkeypatch.setattr(can, "Bus", bus)
    monkeypatch.setattr(can.interface, "Bus", bus)
    sdk = pytest.importorskip("pyAgxArm")
    original = sdk.create_agx_arm_config

    def config(*args, **kwargs):
        kwargs["interface"] = "virtual"
        return original(*args, **kwargs)

    monkeypatch.setattr(sdk, "create_agx_arm_config", config)
    pair = make_motion_pair()
    stop = Event()
    with ExitStack() as stack:
        peers = [
            stack.enter_context(VirtualBus(channel=name)) for name in channels.values()
        ]
        pool = stack.enter_context(ThreadPoolExecutor(2))
        jobs = [
            pool.submit(
                _controller,
                can,
                peer,
                stop,
                minor,
                initial_mode=mode,
                motion_status=int(mode == 1),
            )
            for peer, minor, mode in zip(peers, [23, 11], [left_mode, 6], strict=True)
        ]
        try:
            if left_mode in (1, 6):
                pair.open()
                for arm in pair._arms.values():
                    for bound in zip(*WORK_LIMITS_DEG, strict=True):
                        arm.validate_target(
                            tuple(map(math.radians, bound)), motion_control.MARGIN
                        )
                pair.prepare_shadow()
                pair.step()
                expected = "MOVE_J" if left_mode == 1 else "MOVE_MIT"
                assert pair.feedback_snapshot()["left"].mode_feedback == expected
            else:
                with pytest.raises(ArmNotReady, match="左臂反馈 MOVE_L"):
                    pair.open()
                assert not pair.ready
        finally:
            stop.set()
            pair.close()
        for job in jobs:
            ids = [cid for cid, _ in job.result()]
            assert ids[0] == 0x4AF
            assert ids.count(0x4AF) == 1
            assert 0x151 not in ids
            assert set(ids) == (
                {0x4AF, *range(0x15A, 0x161)} if left_mode in (1, 6) else {0x4AF}
            )


@pytest.mark.parametrize(
    ("reply", "message"),
    [
        (None, "未收到固件版本应答"),
        ({}, "缺少 software_version"),
        ({"software_version": "unknown"}, "固件版本格式错误"),
        ({"software_version": "1.10"}, "不支持固件 1.10"),
        ({"software_version": "1.11"}, "实测固件 1.11 需要 v111，当前配置为 v121"),
    ],
)
def test_bad_left_version_aborts_before_right_connection(rig, reply, message):
    pair, left, right = rig
    left.get_firmware = Mock(return_value=reply)
    with pytest.raises(ArmNotReady, match=message):
        pair.open()
    sdk._create_robot.assert_called_once_with(CHANNELS["left"], "v121")
    assert not left.connected and not right.connected
    assert not left.sent and not right.sent
    for channel in CHANNELS.values():
        assert control.observe_control_lock(channel) == (False, None)
