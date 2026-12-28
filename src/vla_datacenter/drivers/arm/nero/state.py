"""将 SDK 控制连接上的反馈转换为不可变状态，独立于被动 CAN 监听。"""

import math
import time

from vla_datacenter.types.arm import ArmSample, ArmState
from vla_datacenter.types.nero import MAX_AGE_S, ControlMode, MotionStatus

from ..base import ArmNotReady
from .limits import joint_limits
from .sdk import NeroSDKAdapter


def poll_state(sdk: NeroSDKAdapter) -> ArmState | None:
    raw = sdk.feedback()
    if raw is None:
        return None
    now = time.time()
    timestamps = (raw.status_time, *raw.angle_times, *raw.driver_times)
    if any(not 0 <= now - stamp <= MAX_AGE_S for stamp in timestamps):
        raise ArmNotReady(f"{sdk.channel} CAN 反馈时间戳异常或已过期")
    if raw.arm_status != 0 or raw.error != 0:
        raise ArmNotReady(
            f"{sdk.channel} 控制器异常（{raw.arm_status}，错误码 {raw.error}）"
        )
    if raw.teach != 0:
        raise ArmNotReady(f"{sdk.channel} 未退出示教模式")
    if raw.motion not in (MotionStatus.REACHED, MotionStatus.UNREACHED):
        raise ArmNotReady(f"{sdk.channel} 执行状态未知")
    if raw.mode == "UNKNOWN":
        raise ArmNotReady(f"{sdk.channel} 运动模式未知")
    if len(raw.angles) != 7:
        raise ArmNotReady("未收到完整七轴角度")
    limits = sdk.joint_limits()
    enabled = []
    for j, (angle, flags) in enumerate(zip(raw.angles, raw.flags, strict=True), 1):
        # 低速状态的 bit 6 为使能位，其余位均为异常标记。
        if flags not in (0, 0x40):
            raise ArmNotReady(f"关节 {j} 驱动器报告故障")
        enabled.append(flags == 0x40)
        lo, hi = joint_limits(limits, j)
        if not math.isfinite(angle) or not lo <= angle <= hi:
            raise ArmNotReady(f"关节 {j} 角度无效或越界")
    sample = ArmSample(
        raw.angles, raw.status_time, raw.angle_times, min(timestamps), raw.mode
    )
    return ArmState(
        sample,
        raw.source,
        raw.motion,
        tuple(enabled),
        raw.arm_status,
        raw.teach,
        raw.error,
    )


def control_sample(
    state: ArmState, channel: str, *, allow_unreached_j: bool
) -> ArmSample:
    if state.control_mode != ControlMode.CAN_CTRL:
        raise ArmNotReady(f"{channel} 未切换至 CAN 控制")
    if (
        not state.sample.mit
        and not (allow_unreached_j and state.sample.mode_feedback == "MOVE_J")
        and state.motion_status != MotionStatus.REACHED
    ):
        raise ArmNotReady("控制器上一个运动目标尚未到位")
    if not all(state.enabled):
        raise ArmNotReady(f"关节 {state.enabled.index(False) + 1} 未使能")
    return state.sample
