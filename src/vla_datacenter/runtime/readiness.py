"""状态页和采集动作共用的单臂启动条件。控制锁由采集任务另行核对。"""

import math
import time

from vla_datacenter.drivers.arm.home import LIMITS_DEG
from vla_datacenter.runtime.joints import JointSnapshot


def device_issue(snapshot: JointSnapshot) -> str | None:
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
    for i, joint in enumerate(snapshot.joints, 1):
        if joint.index != i or joint.flags is None or joint.enabled is None:
            return f"缺少 J{i} 驱动反馈"
        if any(flag is not False for flag in vars(joint.flags).values()):
            return f"J{i} 驱动器异常"
        if joint.enabled is not True:
            return f"J{i} 未使能"
        low, high = LIMITS_DEG[i - 1]
        if not math.radians(low) <= joint.position_rad <= math.radians(high):
            return f"J{i} 角度超出工作限位"
    return None


def startup_issue(snapshot: JointSnapshot) -> str | None:
    """只判断传入的被动反馈，不打开设备，不切换模式。"""
    if issue := device_issue(snapshot):
        return issue
    if snapshot.control_mode != "CAN_CTRL":
        return "请切换至 CAN"
    if snapshot.mode_feedback != "MOVE_MIT":
        return "请切换至 MOVE_MIT"
    return None
