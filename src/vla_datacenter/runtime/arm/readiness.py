"""状态页、人工模式切换和采集任务共用的设备与运动条件。"""

import math
import time

from vla_datacenter.configs import Side
from vla_datacenter.drivers.arm.home import LIMITS_DEG as WORK_LIMITS_DEG
from vla_datacenter.drivers.arm.nero import LIMITS_DEG as DRIVER_LIMITS_DEG
from vla_datacenter.runtime.resources import Conflict

from .feedback import ALIGNMENT_HINT, JointSnapshot, aligned

ARM_LABELS = {"left": "左臂", "right": "右臂"}


def motion_mode_issue(side: Side, mode: str | None) -> str | None:
    """左臂执行 MIT 指令时可能持续上报 MOVE_J。保留实际反馈值。"""
    if mode == "MOVE_MIT":
        return None
    if side == "left":
        return None if mode == "MOVE_J" else "请切换至 MOVE_J 或 MOVE_MIT"
    return "请切换至 MOVE_MIT"


def device_issue(
    snapshot: JointSnapshot, *, standalone_home: bool = False
) -> str | None:
    """检查机械臂反馈、使能与故障状态，不要求指定的控制来源或运动模式。"""
    if (
        not 0 <= snapshot.age_ms <= 150
        or not 0 <= time.time() - snapshot.timestamp <= 0.15
    ):
        return "关节反馈已过期"
    if snapshot.arm_status is None or snapshot.error_code is None:
        return "缺少控制器反馈"
    if snapshot.arm_status != "NORMAL" or snapshot.error_code != 0:
        return f"控制器异常（{snapshot.arm_status}，错误码 {snapshot.error_code}）"
    if snapshot.motion_status not in (
        "REACH_TARGET_POS_SUCCESSFULLY",
        "REACH_TARGET_POS_FAILED",
    ):
        return "执行状态未知"
    if snapshot.teach_status != "DISABLED":
        return "请退出示教模式" if snapshot.teach_status else "缺少示教状态"
    if len(snapshot.joints) != 7:
        return "七轴反馈不完整"
    limits = DRIVER_LIMITS_DEG if standalone_home else WORK_LIMITS_DEG
    for i, joint in enumerate(snapshot.joints, 1):
        if joint.index != i or joint.flags is None or joint.enabled is None:
            return f"缺少 J{i} 驱动反馈"
        if any(flag is not False for flag in vars(joint.flags).values()):
            return f"J{i} 驱动器异常"
        if joint.enabled is not True:
            return f"J{i} 未使能"
        low, high = limits[i - 1]
        if not math.radians(low) <= joint.position_rad <= math.radians(high):
            return f"J{i} 角度超出工作限位"
    return None


def startup_issue(
    snapshot: JointSnapshot, *, standalone_home: bool = False
) -> str | None:
    """只判断传入的被动反馈，不打开设备，不切换模式。"""
    if issue := device_issue(snapshot, standalone_home=standalone_home):
        return issue
    if snapshot.control_mode != "CAN_CTRL":
        return "请切换至 CAN"
    return motion_mode_issue(snapshot.side, snapshot.mode_feedback)


def mode_issue(snapshot: JointSnapshot) -> str | None:
    issue = device_issue(snapshot)
    if issue:
        return issue
    if snapshot.control_mode not in ("CAN_CTRL", "ETHERNET_CONTROL_MODE"):
        return "当前控制来源不支持切换"
    if snapshot.mode_feedback not in ("MOVE_J", "MOVE_MIT"):
        return "当前运动模式不支持切换"
    if not snapshot.stationary:
        return "请确认七轴静止且速度反馈正常"
    return None


def require_ready(
    snapshots: dict[Side, JointSnapshot],
    *,
    align: bool,
    stationary: bool,
    standalone_home: bool,
) -> None:
    # 等两臂都返回后再判定时效，以免等待另一臂期间首个快照已过期。
    for side, sample in snapshots.items():
        if issue := startup_issue(sample, standalone_home=standalone_home):
            raise Conflict(f"{ARM_LABELS[side]}{issue}")
        if stationary and not sample.stationary:
            raise Conflict(f"请等待{ARM_LABELS[side]}静止且速度反馈正常再回 HOME")
    if align and not aligned(
        tuple(j.position_rad for j in snapshots["left"].joints),
        tuple(j.position_rad for j in snapshots["right"].joints),
    ):
        raise Conflict(ALIGNMENT_HINT)
