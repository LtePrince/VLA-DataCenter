"""读取单臂反馈和协作锁快照。"""

import time
from dataclasses import dataclass

from vla_datacenter.configs import Side, get_arms
from vla_datacenter.drivers.arm.control import observe_control_lock
from vla_datacenter.drivers.arm.feedback import Feedback, read_feedback


@dataclass(frozen=True)
class JointSnapshot(Feedback):
    side: Side
    channel: str
    age_ms: float
    lock_held: bool | None
    lock_pid: int | None


def read_joints(side: Side) -> JointSnapshot:
    config = get_arms()[side]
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
