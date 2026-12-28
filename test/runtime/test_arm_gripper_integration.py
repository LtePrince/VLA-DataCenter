"""真实双臂控制循环配合模拟右爪 SDK 和左爪驱动，不连接硬件。"""

import json
import math
import os
import time
from dataclasses import replace
from threading import Event, get_ident
from types import SimpleNamespace
from unittest.mock import Mock, call

import pytest

from vla_datacenter.configs import get_arms
from vla_datacenter.drivers.arm.nero import sdk
from vla_datacenter.drivers.gripper import ServoState, agx
from vla_datacenter.drivers.gripper.st3215gripper import ST3215Gripper
from vla_datacenter.runtime.gripper import pair as grippers
from vla_datacenter.runtime.gripper import worker as gripper_worker
from vla_datacenter.runtime.motion import control as motion_control
from vla_datacenter.runtime.motion import home, shadow
from vla_datacenter.utils import control_lock as control

from ..gripper.test_gripper_2080 import _CLOSED, _CONFIG, _GRIP_GOAL, _OPEN_GOAL

_INITIAL = _CLOSED + 260
_OBJECT = _CLOSED + 179
_HOME = [4.0] + [0.0] * 6
_ZERO = [0.0] * 7


def _follower():
    # 接管时保留上次夹持的旧目标，实测位置已经不同。
    follower = Mock(spec=ST3215Gripper)
    follower.state = ServoState(
        position=_INITIAL,
        goal=_GRIP_GOAL,
        feedback_goal=_INITIAL,
        enabled=False,
        torque=200,
        max_torque=1000,
        offset=0,
        low=0,
        high=4095,
        load=0,
        voltage=12.2,
        temperature=34,
        moving=False,
        model=2825,
        servo_id=1,
        opening=(_INITIAL - _CLOSED) / (_OPEN_GOAL - _CLOSED),
    )

    def update(**kwargs):
        follower.state = replace(follower.state, **kwargs)

    def move(opening):
        assert opening == 1.0
        update(
            position=_OPEN_GOAL,
            goal=_OPEN_GOAL,
            feedback_goal=_OPEN_GOAL,
            enabled=True,
            opening=1.0,
        )
        return True

    def grip():
        # 模拟夹到物体，负载上升且实测位置没有达到目标。
        update(
            position=_OBJECT,
            goal=_GRIP_GOAL,
            enabled=True,
            load=180,
            opening=(_OBJECT - _CLOSED) / (_OPEN_GOAL - _CLOSED),
        )

    follower.read.side_effect = lambda: follower.state
    follower.move.side_effect = move
    follower.grip.side_effect = grip
    follower.disable.side_effect = lambda: update(enabled=False, load=0)
    return follower


@pytest.fixture
def rig(robot, monkeypatch, tmp_path, make_motion_pair):
    clock = robot.clock
    for module in (motion_control, home, shadow):
        monkeypatch.setattr(module, "time", clock)
    # 双臂软启动使用虚拟时间。两爪反馈时间戳与后台线程共用系统时钟。
    sample_clock = SimpleNamespace(
        time=time.time, monotonic=clock.monotonic, sleep=clock.sleep
    )
    for module in (agx, grippers):
        monkeypatch.setattr(module, "time", sample_clock)
    monkeypatch.setattr(
        motion_control, "_gravity", lambda: Mock(torque=lambda q: (0.0,) * 7)
    )
    left, right = robot, type(robot)()
    master = Mock()
    master.msg = SimpleNamespace(
        mode="angle", value=56.49, force=0.15, status_code=0x40
    )
    master.get_gripper_status.side_effect = lambda: SimpleNamespace(
        timestamp=time.time(), msg=master.msg
    )
    left.init_effector = Mock(side_effect=AssertionError("左夹爪应走串口"))
    right.init_effector = Mock(return_value=master)
    devices = {}
    for side, arm in (("left", left), ("right", right)):
        config = get_arms()[side]
        arm.clock = clock
        arm.version = config.firmware_version
        arm.status.mode_feedback = 6
        arm.angles = _ZERO.copy()
        devices[config.channel] = arm

        def move(*, device=arm, send=arm.move_mit, **cmd):
            send(**cmd)
            device.angles[cmd["joint_index"] - 1] = cmd["p_des"]

        arm.move_mit = move
    monkeypatch.setattr(
        sdk, "_create_robot", lambda channel, firmware: devices[channel]
    )
    path = tmp_path / "gripper.json"
    path.write_bytes(_CONFIG.read_bytes())
    path.chmod(0o600)
    monkeypatch.setenv("VLA_GRIPPER_CONFIG", str(path))
    follower = _follower()

    def assert_control():
        for channel, arm in devices.items():
            assert arm.connected
            assert control.observe_control_lock(channel) == (True, os.getpid())

    follower.open.side_effect = assert_control
    factory = Mock(return_value=follower)
    monkeypatch.setattr(gripper_worker, "ST3215Gripper", factory)
    pair = make_motion_pair()
    pair.open()
    factory.assert_not_called()
    right.init_effector.assert_not_called()
    try:
        yield SimpleNamespace(
            pair=pair,
            left=left,
            right=right,
            master=master,
            follower=follower,
            factory=factory,
            config=path,
        )
    finally:
        pair.close()
    assert pair.gripper_snapshot is None
    assert follower.open.call_count == follower.close.call_count
    left.init_effector.assert_not_called()
    for channel, device in devices.items():
        assert not device.connected
        assert control.observe_control_lock(channel) == (False, None)


def _tick(rig, angle=None):
    if angle is not None:
        rig.master.msg.value = angle
    rig.left.clock.sleep(0.02)
    rig.pair.step()
    return rig.pair.gripper_snapshot


def _until(rig, predicate):
    """持续驱动双臂，等左爪线程发布最新结果。"""
    deadline = time.monotonic() + 2
    while time.monotonic() < deadline:
        sample = _tick(rig)
        if predicate(sample):
            return sample
        time.sleep(0.001)
    pytest.fail(f"未收到预期的夹爪反馈，最后快照 {rig.pair.gripper_snapshot}")


def _settle(rig):
    for _ in range(250):
        _tick(rig)
    _until(rig, lambda _: rig.pair.ready)


@pytest.fixture
def managed(rig):
    rig.pair.prepare_shadow()
    _settle(rig)
    rig.follower.initialize.assert_called_once_with()
    rig.follower.move.assert_called_once_with(1.0)
    rig.follower.grip.assert_not_called()
    rig.master.move_gripper_deg.assert_called_with(63.985, force=0.3)
    return rig


@pytest.fixture
def observe(rig):
    config = json.loads(rig.config.read_bytes())
    rig.config.write_text(
        json.dumps({"mode": "observe", "port": config["port"], "servo_id": 1})
    )
    return rig


def test_observe_reopens_serial_and_reuses_right_sdk(observe):
    rig = observe
    for cycle in (1, 2):
        rig.master.msg.value = 12 + cycle
        rig.follower.state = replace(rig.follower.state, position=2200 + cycle)
        rig.pair.prepare_shadow()
        assert rig.follower.open.call_count == cycle
        assert rig.pair.gripper_snapshot is None
        sample = _until(rig, lambda s: s["follower_count"] == 2200 + cycle)
        assert sample["mode"] == "observe" and sample["master_deg"] == 12 + cycle
        sample.clear()
        assert rig.pair.gripper_snapshot["master_deg"] == 12 + cycle
        rig.pair.finish_shadow()
        assert rig.follower.close.call_count == cycle
        assert rig.pair.gripper_snapshot is None
        assert rig.left.connected and rig.right.connected
    rig.right.init_effector.assert_called_once_with("agx_gripper")
    rig.master.move_gripper_deg.assert_not_called()
    for action in ("initialize", "move", "grip", "enable", "disable"):
        getattr(rig.follower, action).assert_not_called()


def test_shadow_waits_for_released_handle_and_left_open(rig):
    rig.master.msg.value = 12
    rig.pair.prepare_shadow()
    for _ in range(270):
        rig.right.angles[0] = math.radians(1)
        _tick(rig)
        assert not rig.pair.ready and rig.left.angles[0] == 0
    rig.follower.move.assert_not_called()
    rig.follower.grip.assert_not_called()
    rig.master.msg.value = 56.49
    _until(rig, lambda _: rig.pair.ready)
    rig.follower.move.assert_called_once_with(1.0)
    rig.right.angles[0] = math.radians(1)
    _tick(rig)
    assert rig.left.angles[0] > 0


def test_release_does_not_block_arm_tracking_or_replay_intermediate_grips(managed):
    rig = managed
    follower = rig.follower
    _tick(rig, 19.5)
    sample = _until(rig, lambda s: s["follower_count"] == _OBJECT)
    assert sample["grip_requested"] and sample["follower_load"] == 180
    follower.grip.assert_called_once_with()
    # 暂停左爪张开，确认执行 move 的线程和双臂线程独立。
    opened, resume = Event(), Event()
    move = follower.move.side_effect
    arm_thread = get_ident()

    def blocked_move(opening):
        assert get_ident() != arm_thread
        assert not follower.state.enabled
        opened.set()
        assert resume.wait(2)
        return move(opening)

    follower.move.side_effect = blocked_move
    try:
        _tick(rig, 24.26)
        _until(rig, lambda _: opened.is_set())
        for angle in (18, 18, 18, 22, 26, 26, 26):
            rig.right.angles[0] += 0.001
            before = len(rig.left.sent), len(rig.right.sent)
            sample = _tick(rig, angle)
            assert rig.pair.ready and sample["master_deg"] == angle
            assert rig.left.angles == pytest.approx(rig.right.angles)
            assert (len(rig.left.sent), len(rig.right.sent)) == (
                before[0] + 7,
                before[1] + 7,
            )
        assert not sample["grip_requested"]
    finally:
        resume.set()
    _until(rig, lambda s: s["follower_count"] == _OPEN_GOAL)
    follower.grip.assert_called_once_with()
    assert follower.move.call_args_list == [call(1.0), call(1.0)]


@pytest.mark.parametrize("home", [False, True])
def test_stop_keeps_arms_holding_until_open_is_done(managed, home):
    rig = managed
    _tick(rig, 18)
    _until(rig, lambda s: s["follower_count"] == _OBJECT)
    opening, held = Event(), Event()
    move, send = rig.follower.move.side_effect, rig.right.move_mit

    def wait_for_hold(opening_target):
        opening.set()
        assert held.wait(2)
        return move(opening_target)

    def hold(**command):
        send(**command)
        if command["joint_index"] == 7:
            held.set()

    rig.follower.move.side_effect = wait_for_hold
    try:
        _tick(rig, 26)
        _until(rig, lambda _: opening.is_set())
        rig.right.move_mit = hold
        if home:
            rig.pair.home(_HOME, _ZERO, Event(), resume_shadow=True)
            rig.follower.close.assert_not_called()
        else:
            rig.pair.finish_shadow()
            rig.follower.close.assert_called_once_with()
        assert held.is_set()
    finally:
        held.set()
    assert not rig.follower.state.enabled
    assert rig.pair.gripper_snapshot is None and not rig.pair.ready


@pytest.mark.parametrize("fault", ["master", "follower", "can"])
def test_gripper_failure_clears_snapshot_and_stops_both_arms(managed, fault):
    rig = managed
    _tick(rig, 18)
    _until(rig, lambda s: s["follower_count"] == _OBJECT)
    if fault == "master":
        rig.master.get_gripper_status.side_effect = lambda: None
    elif fault == "can":
        rig.right.has_comm_error = lambda: True
    else:
        rig.follower.read.side_effect = RuntimeError("左夹爪离线")
    with pytest.raises(RuntimeError, match="夹爪|CAN"):
        _until(rig, lambda _: False)
    # 反馈中断不能触发松手或再次张开。
    rig.follower.disable.assert_not_called()
    rig.follower.move.assert_called_once_with(1.0)
    rig.follower.close.assert_called_once_with()
    assert not rig.pair.ready and rig.pair.gripper_snapshot is None
    sent = len(rig.left.sent), len(rig.right.sent)
    with pytest.raises(RuntimeError):
        rig.pair.step()
    assert sent == (len(rig.left.sent), len(rig.right.sent))


def test_standalone_home_leaves_observe_devices_disconnected(observe):
    observe.pair.home(_ZERO, _ZERO, Event())
    observe.right.init_effector.assert_not_called()
    observe.factory.assert_not_called()
    assert not observe.left.sent and not observe.right.sent


def test_cancelled_home_does_not_open_left_gripper(rig):
    stop = Event()
    stop.set()
    with pytest.raises(RuntimeError, match="取消"):
        rig.pair.home(_HOME, _ZERO, stop)
    rig.factory.assert_not_called()
    rig.right.init_effector.assert_not_called()
    assert not rig.left.sent and not rig.right.sent


@pytest.mark.parametrize("resume", [False, True])
def test_home_requires_confirmed_release_before_arm_targets(rig, resume):
    if resume:
        rig.pair.prepare_shadow()
        _settle(rig)
    before = len(rig.left.sent), len(rig.right.sent)
    rig.follower.disable.side_effect = RuntimeError("左夹爪卸力失败")
    with pytest.raises(RuntimeError, match="卸力失败"):
        rig.pair.home(_HOME, _ZERO, Event(), resume_shadow=resume)
    assert before == (len(rig.left.sent), len(rig.right.sent))
    assert not rig.pair.ready
    rig.follower.close.assert_called_once_with()


def test_missed_arm_goal_prevents_gripper_opening(rig):
    # 右臂保持在零位。4° 低于 5° 跟踪保护且超过 HOME 到位容差。
    rig.right.move_mit = type(rig.right).move_mit.__get__(rig.right)
    with pytest.raises(RuntimeError, match="未到达目标位置"):
        rig.pair.home(_HOME, _ZERO, Event())
    rig.follower.move.assert_not_called()
    rig.follower.disable.assert_called_once_with()
    rig.follower.close.assert_called_once_with()
    rig.right.init_effector.assert_not_called()


@pytest.mark.parametrize("goal", [_ZERO, _HOME])
def test_standalone_home_opens_left_only_after_arrival(rig, goal):
    follower = rig.follower
    follower.state = replace(follower.state, enabled=True, load=180)
    writes = []
    disable, move = follower.disable.side_effect, follower.move.side_effect

    def release():
        writes.append(("disable", len(rig.left.sent), len(rig.right.sent)))
        disable()

    def open_at_home(opening):
        writes.append(("move", rig.left.angles.copy(), rig.right.angles.copy()))
        return move(opening)

    follower.disable.side_effect = release
    follower.move.side_effect = open_at_home
    rig.pair.home(goal, _ZERO, Event())
    assert [cmd for cmd, *_ in writes] == ["disable", "move", "disable"]
    assert writes[0] == ("disable", 0, 0)
    for angles in writes[1][1:]:
        assert angles == pytest.approx(list(map(math.radians, goal)))
    follower.move.assert_called_once_with(1.0)
    follower.close.assert_called_once_with()
    rig.right.init_effector.assert_not_called()
    assert not follower.state.enabled and rig.pair.gripper_snapshot is None


@pytest.mark.parametrize("cancel", [False, True])
def test_home_detects_overload_and_cancellation_during_opening(rig, cancel):
    stop = Event()
    move = rig.follower.move.side_effect

    def interrupt(opening):
        assert opening == 1.0
        if cancel:
            # 成功到位时先同步模拟舵机的目标和使能位，再通知双臂取消。
            arrived = move(opening)
            stop.set()
            return arrived
        # move 遇阻会自行失能并返回 False。
        rig.follower.state = replace(rig.follower.state, enabled=False)
        return False

    rig.follower.move.side_effect = interrupt
    with pytest.raises(RuntimeError, match="取消" if cancel else "负载|超载|张开"):
        rig.pair.home(_HOME, _ZERO, stop)
    rig.follower.move.assert_called_once_with(1.0)
    rig.follower.close.assert_called_once_with()
    assert not rig.pair.ready and rig.pair.gripper_snapshot is None


def test_shadow_home_reuses_connection_and_waits_for_new_release(managed):
    rig = managed
    _tick(rig, 18)
    _until(rig, lambda s: s["follower_count"] == _OBJECT)
    rig.master.get_gripper_status.reset_mock()
    rig.master.move_gripper_deg.reset_mock()
    rig.pair.home(_HOME, _ZERO, Event(), resume_shadow=True)
    rig.master.get_gripper_status.assert_not_called()
    rig.master.move_gripper_deg.assert_not_called()
    assert not rig.pair.ready and rig.pair.gripper_snapshot is None
    rig.follower.close.assert_not_called()
    assert not rig.follower.state.enabled and rig.follower.state.position == _OPEN_GOAL

    for _ in range(270):
        _tick(rig, 18)
        assert not rig.pair.ready
    rig.follower.grip.assert_called_once_with()
    rig.master.msg.value = 56.49
    _until(rig, lambda _: rig.pair.ready)
    rig.follower.open.assert_called_once_with()
    rig.right.init_effector.assert_called_once_with("agx_gripper")
    rig.follower.grip.assert_called_once_with()
