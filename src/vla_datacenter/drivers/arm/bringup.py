"""NERO 单臂上电初始化。仅供人工独占会话调用。"""

import math
import time

from .base import ArmNotReady
from .control import ControlLease
from .nero import _GROUPS, _MAX_AGE, _PERIOD, NeroArm, _drift, _State

_STILL = math.radians(0.2)
_HOLD = math.radians(5)


def _wait_feedback(arm: NeroArm, robot, lease: ControlLease) -> _State:
    """1.11 冷启动可能连固件查询都没有应答。已有推流时避免重写联动配置。"""
    start = time.monotonic()
    requested = False
    while time.monotonic() - start < 3:
        lease.verify()
        state = arm._read_state()
        if state is not None:
            return state
        if (
            arm.firmware == "v111"
            and not requested
            and time.monotonic() - start >= 0.3
            and robot.get_arm_status() is None
            and all(getattr(robot._parser, group, None) is None for group in _GROUPS)
            and all(robot.get_driver_states(i) is None for i in range(1, 8))
        ):
            robot.set_normal_mode()
            requested = True
        time.sleep(_PERIOD)
    raise ArmNotReady(f"{arm.channel} 等待七轴反馈超时，请检查供电和 CAN 推流")


def _still(
    arm: NeroArm,
    lease: ControlLease,
    first: _State,
    *,
    after: float,
    enabling: bool = False,
) -> _State:
    """连续观察新反馈，不把 MOVE_J 未到位直接判定为正在运动。"""
    start = last = time.monotonic()
    stable_since = None
    while time.monotonic() - start < (3.0 if enabling else 1.0):
        lease.verify()
        state = arm._read_state()
        if state is None:
            raise ArmNotReady("初始化期间关节反馈中断")
        now = time.monotonic()
        if now - last > _MAX_AGE:
            raise ArmNotReady("初始化静止检查中断，请重新核对现场状态")
        last = now
        if (state.source, state.sample.mode_feedback) != (
            first.source,
            first.sample.mode_feedback,
        ):
            raise ArmNotReady("初始化期间控制来源或运动模式变化")
        if _drift(state.sample, first.sample) > _STILL:
            raise ArmNotReady("初始化期间关节移动超过 0.2°，请确认原任务已停止")
        # 部分固件只推角度。收到高速帧时也核对实测速度，避免漏掉往返运动。
        parser = arm._connected()._parser
        for index in range(1, 8):
            motor = getattr(parser, f"motor_state_{index}", None)
            if motor is not None and not (
                0 <= time.time() - motor.timestamp <= _MAX_AGE
                and abs(motor.msg.velocity) <= 0.02
            ):
                raise ArmNotReady(f"关节 {index} 尚未静止或速度反馈异常")
        if not enabling and state.enabled != first.enabled:
            raise ArmNotReady("初始化期间关节使能状态变化")
        if enabling and any(
            old and not new
            for old, new in zip(first.enabled, state.enabled, strict=True)
        ):
            raise ArmNotReady("使能期间关节意外失能")
        if state.sample.oldest_time > after and (not enabling or all(state.enabled)):
            if stable_since is None:
                stable_since = now
            elif now - stable_since >= 0.3:
                return state
        elif stable_since is not None:
            raise ArmNotReady("初始化期间七轴使能或反馈中断")
        time.sleep(_PERIOD)
    if enabling:
        raise ArmNotReady("未确认七轴全部使能，请检查机械臂和供电")
    raise ArmNotReady("初始化未收到连续更新的七轴反馈")


def _enter_hold(arm: NeroArm, robot, lease: ControlLease, state: _State) -> None:
    target = state.sample
    arm.validate_target(target.angles)
    if not all(state.enabled) or robot.get_auto_set_motion_mode_enabled() is not False:
        raise ArmNotReady("七轴未使能或 SDK 自动模式切换未关闭")

    def check():
        lease.verify()
        if not 0 <= time.time() - sample.oldest_time <= _MAX_AGE:
            raise ArmNotReady("持位前反馈已过期")

    sample = target
    check()
    start = time.monotonic()
    if state.source != robot.ARM_STATUS.CtrlMode.CAN_CTRL or not target.mit:
        robot.set_motion_mode("mit")
        arm._connected()
    # 同一周期立即给出实测位置，严禁在无目标的 MIT 模式下等待回执。
    arm.command(target.angles, check=check)
    sent = time.time()
    while True:
        lease.verify()
        current = arm._read_state()
        if current is None or not all(current.enabled):
            raise ArmNotReady("初始化持位时关节反馈中断或失能")
        sample = current.sample
        if _drift(sample, target) > _HOLD:
            raise ArmNotReady("初始化持位偏离实测姿态超过 5°")
        if time.monotonic() - start >= _MAX_AGE:
            raise ArmNotReady("未收到新的 CAN + MOVE_MIT 确认，请检查实际模式")
        if sample.status_time > sent:
            if current.source == robot.ARM_STATUS.CtrlMode.CAN_CTRL and sample.mit:
                break
            if (current.source, sample.mode_feedback) != (
                state.source,
                target.mode_feedback,
            ):
                raise ArmNotReady("初始化期间收到意外的控制来源或运动模式")
        time.sleep(0.003)

    last = start
    while True:
        time.sleep(max(0, last + _PERIOD - time.monotonic()))
        sample = arm.sample()
        check()
        now = time.monotonic()
        if now - last > _MAX_AGE:
            raise ArmNotReady("初始化持位控制周期超时")
        if not sample.mit or _drift(sample, target) > _HOLD:
            raise ArmNotReady("原位保持时退出 MOVE_MIT 或偏离初始姿态超过 5°")
        if now - start >= 1.0:
            return
        last = now
        arm.command(target.angles, check=check)


def initialize(arm: NeroArm, robot, lease: ControlLease, expected_version: str) -> None:
    lease.verify()
    robot.set_auto_set_motion_mode_enabled(False)
    if robot.get_auto_set_motion_mode_enabled() is not False:
        raise ArmNotReady("SDK 自动模式切换未关闭")
    first = _wait_feedback(arm, robot, lease)
    # 允许待机、CAN、WEB。示教、联动和离线轨迹等控制来源不得接管。
    if first.source not in (0, 1, 3) or first.sample.mode_feedback not in (
        "MOVE_P",
        "MOVE_J",
        "MOVE_MIT",
    ):
        raise ArmNotReady("当前控制来源或运动模式不支持初始化")
    actual = arm.verify_firmware()
    if actual != expected_version:
        raise ArmNotReady(f"实测固件 {actual} 与配置 {expected_version} 不符")

    state = _still(arm, lease, first, after=time.time())
    # 已有急停、保护或故障均在 _read_state 中拦截，不能通过清错绕过。
    robot.clear_joint_error()
    state = _still(arm, lease, state, after=time.time())
    if not all(state.enabled):
        # SDK enable() 会隐式重发模式指令。只使用相同的全轴使能报文。
        robot._send_msg(
            robot._MSG_MotorEnableDisableConfig(joint_index=8, enable_flag=2)
        )
        state = _still(arm, lease, state, after=time.time(), enabling=True)
    _enter_hold(arm, robot, lease, state)
