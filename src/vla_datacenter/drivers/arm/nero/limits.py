"""现场限位与设备 SDK 限位取交集。校验时均使用弧度。"""

import math

from vla_datacenter.types.nero import LIMITS_DEG

from ..base import ArmNotReady


def joint_limits(limits, joint: int) -> tuple[float, float]:
    """反馈和目标都使用 SDK 限位与现场限位的交集，单位为弧度。"""
    lo, hi = limits[f"joint{joint}"]
    lower, upper = LIMITS_DEG[joint - 1]
    return max(lo, math.radians(lower)), min(hi, math.radians(upper))


def validate_target(
    channel: str, limits, target: tuple[float, ...], margin: float
) -> None:
    if len(target) != 7:
        raise ArmNotReady("需要七个关节目标")
    for j, angle in enumerate(target, 1):
        lo, hi = joint_limits(limits, j)
        if (
            not math.isfinite(angle)
            or not lo + margin - 1e-12 <= angle <= hi - margin + 1e-12
        ):
            raise ArmNotReady(f"{channel} 关节 {j} 目标超出工作限位")
