"""单臂静止采样与 CLI 原位持位流程。"""

import math
import time

from vla_datacenter.drivers.arm import Arm, ArmNotReady, ArmSample
from vla_datacenter.types.nero import MAX_AGE_S

from .feedback import max_joint_distance

PERIOD = 1 / 50


def drift(a: ArmSample, b: ArmSample) -> float:
    return max_joint_distance(a.angles, b.angles)


def stationary_sample(arm: Arm) -> ArmSample:
    deadline = time.monotonic() + 2.0
    first = None
    while time.monotonic() < deadline:
        current = arm.poll()
        if current is None:
            if first is not None:
                raise ArmNotReady("关节反馈中断")
        elif first is None:
            first = current
            started = time.monotonic()
        elif drift(current, first) > math.radians(0.5):
            raise ArmNotReady("接管前检测到关节移动")
        elif time.monotonic() - started >= 0.2 and all(
            new > old for new, old in zip(current.angle_times, first.angle_times)
        ):
            return current
        time.sleep(PERIOD)
    raise ArmNotReady("等待完整、持续的七轴反馈超时")


def hold_current(arm: Arm, duration_s: float = 1.0) -> tuple[float, ...]:
    """冻结一次静止姿态，在给定时间内以 50 Hz 重发七轴 MIT 目标。"""
    if not math.isfinite(duration_s) or duration_s < 0.2:
        raise ValueError("保持时间至少 0.2 秒，以便验证 MOVE_MIT 反馈")
    arm.verify_control()
    arm.verify_firmware()
    target = stationary_sample(arm)
    if not target.mit or arm.auto_mode_enabled():
        raise ArmNotReady("保持原位需要先人工切换至 CAN 和 MOVE_MIT")
    start = time.monotonic()
    end = start + duration_s
    confirmed = False
    first_cycle_sent = None
    while True:
        sample = arm.poll()
        if sample is None or drift(sample, target) > math.radians(5):
            raise ArmNotReady("关节反馈中断或偏离初始姿态超过 5 度")
        now = time.monotonic()
        if not sample.mit:
            raise ArmNotReady("控制器已退出 MOVE_MIT")
        if first_cycle_sent is not None and sample.status_time > first_cycle_sent:
            confirmed = True
        if (now - start >= MAX_AGE_S or now >= end) and not confirmed:
            raise ArmNotReady("未收到新的 MOVE_MIT 状态反馈")
        if now >= end:
            return target.angles
        arm.move_mit(target.angles, check=arm.verify_control)
        if first_cycle_sent is None:
            first_cycle_sent = time.time()
        time.sleep(max(0, min(end, now + PERIOD) - time.monotonic()))
