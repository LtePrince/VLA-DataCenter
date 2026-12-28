"""读取单臂反馈和协作锁快照，共享双臂对齐判定。"""

import math
import time
from dataclasses import dataclass

from vla_datacenter.configs import ArmConfig, Side
from vla_datacenter.drivers.arm.nero.feedback import read_feedback
from vla_datacenter.types.arm import Feedback
from vla_datacenter.utils.control_lock import observe_control_lock

MATCH_RAD = math.radians(3)
ALIGNMENT_HINT = "运动后跟随误差大于 3°，请回 HOME 校正"


def max_joint_distance(a: tuple[float, ...], b: tuple[float, ...]) -> float:
    return max(abs(x - y) for x, y in zip(a, b, strict=True))


def aligned(left: tuple[float, ...], right: tuple[float, ...]) -> bool:
    return max_joint_distance(left, right) <= MATCH_RAD


@dataclass(frozen=True)
class JointSnapshot(Feedback):
    side: Side
    channel: str
    age_ms: float
    lock_held: bool | None
    lock_pid: int | None

    @property
    def stationary(self) -> bool:
        return len(self.joints) == 7 and all(
            j.velocity_rad_s is not None and abs(j.velocity_rad_s) <= 0.02
            for j in self.joints
        )


def read_joints(side: Side, *, config: ArmConfig) -> JointSnapshot:
    channel = config.channel
    lock_held, lock_pid = observe_control_lock(channel)
    feedback = read_feedback(channel, config.sdk_profile)
    return JointSnapshot(
        **vars(feedback),
        side=side,
        channel=channel,
        age_ms=round((time.time() - feedback.timestamp) * 1000, 2),
        lock_held=lock_held,
        lock_pid=lock_pid,
    )
