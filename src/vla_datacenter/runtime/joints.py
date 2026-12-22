"""读取单臂反馈和协作锁快照。"""

import time
from dataclasses import dataclass
from typing import Literal

from vla_datacenter.drivers.arm.control import observe_control_lock
from vla_datacenter.drivers.arm.feedback import Feedback, read_feedback

Side = Literal["left", "right"]
_CHANNELS = {"left": "can_nero_left", "right": "can_nero_right"}


@dataclass(frozen=True)
class JointSnapshot(Feedback):
    side: Side
    channel: str
    age_ms: float
    lock_held: bool | None
    lock_pid: int | None


def read_joints(side: Side) -> JointSnapshot:
    channel = _CHANNELS[side]
    lock_held, lock_pid = observe_control_lock(channel)
    feedback = read_feedback(channel)
    return JointSnapshot(
        **vars(feedback),
        side=side,
        channel=channel,
        age_ms=round((time.time() - feedback.timestamp) * 1000, 2),
        lock_held=lock_held,
        lock_pid=lock_pid,
    )
