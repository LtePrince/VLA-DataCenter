"""单臂初始化命令和持有控制锁期间的连接管理。"""

import logging
import math
import time

from pydantic import BaseModel, ConfigDict, field_validator

from vla_datacenter.configs import Side
from vla_datacenter.drivers.arm import (
    ArmNotReady,
    ArmSample,
    ArmState,
    InitializableArm,
)
from vla_datacenter.types.nero import MAX_AGE_S, ControlMode
from vla_datacenter.utils.control_lock import ArmBusy, control_session

from .endpoint import ArmEndpoint
from .hold import PERIOD, drift

_STILL = math.radians(0.2)
_HOLD = math.radians(5)
# 左臂接收 MIT 目标后可能一直上报 MOVE_J，包括上一目标未到位。
_LEFT_HOLD_MODES = ("MOVE_J", "MOVE_MIT")


class ArmInitialization(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True, frozen=True)
    confirmed: bool
    enable_hold_confirmed: bool

    @field_validator("confirmed", "enable_hold_confirmed")
    @classmethod
    def require_confirmation(cls, value: bool) -> bool:
        if not value:
            raise ValueError("请确认原任务已终止、现场已支撑并允许使能和原位保持")
        return value


def initialize_arm(endpoint: ArmEndpoint) -> ArmSample:
    """只在 Manager 核对人工确认且占用手动操作权限后调用。"""
    config = endpoint.config
    with control_session(config.channel) as (lease,):
        arm = endpoint.create_driver()
        try:
            arm.open(lease=lease, manual_mode=False)
            sample = initialize(arm, config.firmware_version, side=endpoint.side)
            lease.verify()
            return sample
        except (ArmNotReady, ArmBusy):
            raise
        except Exception as exc:
            logging.getLogger(__name__).exception("%s 机械臂初始化中断", config.channel)
            raise RuntimeError("机械臂初始化通信异常") from exc
        finally:
            arm.close()


def initialize(
    arm: InitializableArm,
    expected_version: str,
    *,
    side: Side | None = None,
) -> ArmSample:
    """按现场固件检查、清错、按需使能，再按反馈位置短时持位。"""
    arm.prepare_initialization()
    first = _wait_feedback(arm)
    # 允许待机、CAN、WEB。示教、联动和离线轨迹等控制来源不得接管。
    if first.control_mode not in (
        ControlMode.STANDBY,
        ControlMode.CAN_CTRL,
        ControlMode.ETHERNET_CONTROL_MODE,
    ) or first.sample.mode_feedback not in (
        "MOVE_P",
        "MOVE_J",
        "MOVE_MIT",
    ):
        raise ArmNotReady("当前控制来源或运动模式不支持初始化")
    actual = arm.verify_firmware()
    if actual != expected_version:
        raise ArmNotReady(f"实测固件 {actual} 与配置 {expected_version} 不符")

    state = _wait_update(arm, first, side=side)
    # 已有急停、保护或故障均在 poll_state 中拦截，不能通过清错绕过。
    arm.clear_error()
    state = _wait_update(arm, state, side=side)
    if not all(state.enabled):
        arm.enable()
        state = _wait_update(arm, state, side=side, enabling=True)
    return _enter_hold(arm, state, allow_j=side == "left")


def _wait_feedback(arm: InitializableArm) -> ArmState:
    """1.11 冷启动可能连固件查询都没有应答。已有推流时避免重写联动配置。"""
    start = time.monotonic()
    requested = False
    while time.monotonic() - start < 3:
        arm.verify_control()
        state = arm.poll_state()
        if state is not None:
            return state
        if arm.firmware == "v111" and not requested and time.monotonic() - start >= 0.3:
            requested = arm.request_feedback()
        time.sleep(PERIOD)
    raise ArmNotReady(f"{arm.channel} 等待七轴反馈超时，请检查供电和 CAN 推流")


def _check_still(arm: InitializableArm, first: ArmState, state: ArmState) -> None:
    if drift(state.sample, first.sample) > _STILL:
        raise ArmNotReady("初始化期间关节移动超过 0.2°，请确认原任务已停止")
    # 部分固件只推角度。收到高速帧时也核对实测速度，避免漏掉往返运动。
    for index, motor in enumerate(arm.motor_velocities(), 1):
        if motor is None:
            continue
        timestamp, velocity = motor
        if not (0 <= time.time() - timestamp <= MAX_AGE_S and abs(velocity) <= 0.02):
            raise ArmNotReady(f"关节 {index} 尚未静止或速度反馈异常")


def _wait_update(
    arm: InitializableArm,
    first: ArmState,
    *,
    side: Side | None,
    enabling: bool = False,
) -> ArmState:
    """等待七轴反馈全部更新。左臂不额外等待静止观察窗口。"""
    modes = (first.sample.mode_feedback,)
    if side == "left" and first.sample.mode_feedback in _LEFT_HOLD_MODES:
        modes = _LEFT_HOLD_MODES
    require_still = side != "left"
    after = time.time()
    start = last = time.monotonic()
    stable_since = None
    while time.monotonic() - start < (3.0 if enabling else 1.0):
        arm.verify_control()
        state = arm.poll_state()
        if state is None:
            raise ArmNotReady("初始化期间关节反馈中断")
        now = time.monotonic()
        if now - last > MAX_AGE_S:
            stage = "静止检查" if require_still else "反馈检查"
            raise ArmNotReady(f"初始化{stage}中断，请重新核对现场状态")
        last = now
        if (
            state.control_mode != first.control_mode
            or state.sample.mode_feedback not in modes
        ):
            raise ArmNotReady("初始化期间控制来源或运动模式变化")
        if require_still:
            _check_still(arm, first, state)
        if not enabling and state.enabled != first.enabled:
            raise ArmNotReady("初始化期间关节使能状态变化")
        if enabling and any(
            old and not new
            for old, new in zip(first.enabled, state.enabled, strict=True)
        ):
            raise ArmNotReady("使能期间关节意外失能")
        if state.sample.oldest_time > after and (not enabling or all(state.enabled)):
            if not require_still:
                return state
            if stable_since is None:
                stable_since = now
            elif now - stable_since >= 0.3:
                return state
        elif stable_since is not None:
            raise ArmNotReady("初始化期间七轴使能或反馈中断")
        time.sleep(PERIOD)
    if enabling:
        raise ArmNotReady("未确认七轴全部使能，请检查机械臂和供电")
    raise ArmNotReady("初始化未收到连续更新的七轴反馈")


def _enter_hold(arm: InitializableArm, state: ArmState, *, allow_j: bool) -> ArmSample:
    modes = _LEFT_HOLD_MODES if allow_j else ("MOVE_MIT",)
    target = state.sample
    arm.validate_target(target.angles)
    if not all(state.enabled) or arm.auto_mode_enabled():
        raise ArmNotReady("七轴未使能或 SDK 自动模式切换未关闭")

    def check():
        arm.verify_control()
        if not 0 <= time.time() - sample.oldest_time <= MAX_AGE_S:
            raise ArmNotReady("持位前反馈已过期")

    sample = target
    check()
    start = time.monotonic()
    if state.control_mode != ControlMode.CAN_CTRL or not target.mit:
        arm.select_mit()
    # 同一周期立即给出实测位置，严禁在无目标的 MIT 模式下等待回执。
    arm.move_mit(target.angles, check=check)
    sent = time.time()
    while True:
        arm.verify_control()
        current = arm.poll_state()
        if current is None or not all(current.enabled):
            raise ArmNotReady("初始化持位时关节反馈中断或失能")
        sample = current.sample
        if drift(sample, target) > _HOLD:
            raise ArmNotReady("初始化持位偏离实测姿态超过 5°")
        if time.monotonic() - start >= MAX_AGE_S:
            expected = " 或 ".join(modes)
            raise ArmNotReady(f"未收到新的 CAN + {expected} 确认，请检查实际模式")
        if sample.status_time > sent:
            if (
                current.control_mode == ControlMode.CAN_CTRL
                and sample.mode_feedback in modes
            ):
                break
            if (current.control_mode, sample.mode_feedback) != (
                state.control_mode,
                target.mode_feedback,
            ):
                raise ArmNotReady("初始化期间收到意外的控制来源或运动模式")
        time.sleep(0.003)

    last = start
    while True:
        time.sleep(max(0, last + PERIOD - time.monotonic()))
        sample = arm.sample(allow_unreached_j=allow_j)
        check()
        now = time.monotonic()
        if now - last > MAX_AGE_S:
            raise ArmNotReady("初始化持位控制周期超时")
        if sample.mode_feedback not in modes:
            raise ArmNotReady(f"原位保持时运动模式异常（{sample.mode_feedback}）")
        if drift(sample, target) > _HOLD:
            raise ArmNotReady("初始化持位偏离实测姿态超过 5°")
        if now - start >= 1.0:
            return sample
        last = now
        arm.move_mit(target.angles, check=check)
