"""仅向左臂和左爪发送目标。首帧前平滑接近，正式回放不改变采样点。"""

import time
from dataclasses import dataclass
from threading import Event

from vla_datacenter.drivers.arm import Arm, ArmNotReady
from vla_datacenter.runtime.arm.feedback import max_joint_distance
from vla_datacenter.runtime.gripper import GripperManager, GripperWorker
from vla_datacenter.utils.storage import ReplayFrame

from .control import MARGIN, TIMEOUT, MotionCancelled, MotionControl
from .trajectory import PERIOD, scheduled_frames

# 沿用影子模式对示教关节速度的上限。提前拒绝跳变，不裁剪原始角度。
_MAX_STEP = 2.0 * PERIOD


@dataclass(slots=True)
class ReplayStatus:
    state: str = "idle"
    job_id: str | None = None
    session_id: str | None = None
    sent: int = 0
    total: int = 0
    error: str | None = None


def _validate(arm: Arm, frames: tuple[ReplayFrame, ...], stop: Event) -> None:
    previous = frames[0].angles
    for i, frame in enumerate(frames, 1):
        if stop.is_set():
            return
        try:
            arm.validate_target(frame.angles, MARGIN)
        except ArmNotReady as exc:
            raise ArmNotReady(f"第 {i} 帧，{exc}") from exc
        if max_joint_distance(previous, frame.angles) > _MAX_STEP:
            raise ArmNotReady(f"第 {i} 帧左臂关节跳变超过 2 rad/s")
        previous = frame.angles


def _stream(
    control: MotionControl,
    gripper: GripperWorker,
    frames: tuple[ReplayFrame, ...],
    stop: Event,
    job: ReplayStatus,
) -> None:
    for i, frame in enumerate(
        scheduled_frames(frames, control.command_starts[0], stop), 1
    ):
        control.drive({"left": frame.angles})
        job.sent = i
        if stop.is_set():
            return
        gripper.set_target(frame.opening)
    # 不追加末帧持位、回 HOME 或卸力。仅确认末帧夹爪请求没有被关闭串口吞掉。
    if not stop.is_set():
        gripper.wait_for_target()


def replay(
    arm: Arm,
    grippers: GripperManager,
    frames: tuple[ReplayFrame, ...],
    stop: Event,
    job: ReplayStatus,
) -> None:
    """调用方持有左臂控制锁。进度只统计完整发出的七轴采集帧。"""

    def check() -> None:
        if stop.is_set():
            raise MotionCancelled("左臂回放已取消")
        arm.verify_control()

    check()
    arm.verify_firmware()
    _validate(arm, frames, stop)
    check()
    with grippers.open_follower(check) as gripper:

        def verify() -> None:
            check()
            gripper.check_feedback()
            if control.command_starts and (
                time.monotonic() - control.command_starts[0] > TIMEOUT
            ):
                raise ArmNotReady("左臂回放控制周期超时")

        control = MotionControl({"left": arm}, verify)
        current = control.stationary()
        control.establish(current)
        while True:
            tick = time.monotonic()
            control.hold()
            opened = gripper.set_target(1)
            control.pause(tick)
            if opened:
                break

        control.move_to(frames[0].angles, stop)
        verify()
        job.state = "running"
        _stream(control, gripper, frames, stop, job)
