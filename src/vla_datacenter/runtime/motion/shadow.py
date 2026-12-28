"""影子跟随、主臂柔顺过渡和夹爪同步，运行在同一个双臂运动线程。"""

import math
import time
from threading import Event
from time import thread_time

from vla_datacenter.drivers.arm import Arm, ArmNotReady
from vla_datacenter.runtime.arm.feedback import (
    ALIGNMENT_HINT,
    MATCH_RAD,
    aligned,
    max_joint_distance,
)
from vla_datacenter.runtime.gripper import GripperManager, GripperPair, HomeGripper

from .control import TIMEOUT, MotionControl
from .trajectory import PERIOD, Poses, smooth_step


class ShadowController:
    def __init__(self, control: MotionControl, grippers: GripperManager):
        self._control = control
        self._gripper_manager = grippers
        self.active = False
        self._grippers: GripperPair | None = None
        self._grippers_active = False
        self._gripper_sample: dict | None = None

    @property
    def gripper_snapshot(self) -> dict | None:
        snapshot = self._gripper_sample
        return None if snapshot is None else dict(snapshot)

    def close(self, *, release: bool) -> None:
        self.active = False
        try:
            self._close_grippers(release=release)
        finally:
            self._grippers = None

    def _close_grippers(self, *, release: bool = True) -> None:
        self._gripper_sample = None
        if self._grippers_active:
            self._grippers_active = False
            self._grippers.close(release=release)

    def _drain_grippers(self, stop: Event | None = None) -> None:
        """已发出的张开指令不可抢占，等待时按原周期维持双臂目标。"""

        def hold():
            now = time.monotonic()
            if now - self._tick >= TIMEOUT:
                raise ArmNotReady("等待左夹爪期间双臂控制周期超时")
            self._control.hold(
                kp=10 - 8.5 * self._soft,
                kd=0.8 - 0.5 * self._soft,
                stop=stop,
            )
            self._tick = now
            self._control.pause(now)

        self._grippers.drain(hold)

    @property
    def ready(self) -> bool:
        return (
            self.active
            and self._control.confirmed
            and self._soft >= 1.0
            and (not self._grippers_active or self._grippers.ready)
            and time.monotonic() - self._tick < TIMEOUT
        )

    def prepare(self, right: Arm) -> None:
        if self.active:
            raise ArmNotReady("影子模式已启动")
        self._control.prepare_gravity()
        if self._grippers is None:
            self._grippers = self._gripper_manager.create_pair(
                right, self._control.verify
            )
        if self._grippers is not None:
            self._grippers_active = True
            self._grippers.open()
        current = self._control.stationary()
        if not aligned(current["left"], current["right"]):
            raise ArmNotReady(ALIGNMENT_HINT)
        self._start_following(current)

    def _start_following(self, target: Poses, stop: Event | None = None):
        self._control.gravity_load(target["right"])
        self._control.establish(target, stop)
        self._previous = self._control.measure()["right"]
        self._began = time.monotonic()
        self._tick = self._began - PERIOD
        self._start = target["right"]
        self._gain_start = self._control.gravity_gain
        self._soft = 0.0
        self.active = True

    def step(self) -> None:
        if not self.active:
            raise ArmNotReady("影子模式未就绪")
        now = time.monotonic()
        cpu_start = thread_time()
        dt = now - self._tick
        if not 0 <= dt <= TIMEOUT:
            raise ArmNotReady("影子模式控制循环超时")
        current = self._control.measure()
        master = current["right"]
        if max_joint_distance(master, self._previous) > 2 * max(dt, 0.001):
            raise ArmNotReady("主臂移动过快")
        age = now - self._began
        self._control.gravity_gain = self._gain_start + (
            1 - self._gain_start
        ) * smooth_step(age / 2)
        self._soft = smooth_step((age - 2) / 3)
        matching_grip = self._grippers_active and not self._grippers.ready
        if (age < 5 or matching_grip) and max_joint_distance(
            master, self._start
        ) > MATCH_RAD:
            raise ArmNotReady("主臂柔顺过渡期间偏移过大")
        if max_joint_distance(master, current["left"]) > math.radians(15):
            raise ArmNotReady("主从臂位置偏差过大")
        max_delta = min(dt, PERIOD) * (0.3 if age < 1.5 else 1.0)
        follower = tuple(
            x + max(-max_delta, min(y - x, max_delta))
            for x, y in zip(self._control.last_targets["left"], master, strict=True)
        )
        self._control.drive(
            # 夹爪对位期间只维持双臂起始目标，不提前跟随右臂动作。
            self._control.last_targets
            if matching_grip
            else {"left": follower, "right": self._start if age < 5 else master},
            kp=10 - 8.5 * self._soft,
            kd=0.8 - 0.5 * self._soft,
            before_send=(
                self._grippers.check_before_send if self._grippers_active else None
            ),
        )
        if self._grippers_active:
            before_grip = time.monotonic()
            arm_cpu = thread_time() - cpu_start
            try:
                self._gripper_sample = dict(self._grippers.step())
                if (
                    matching_grip
                    and self._grippers.ready
                    and not aligned(current["left"], master)
                ):
                    raise ArmNotReady(ALIGNMENT_HINT)
            except RuntimeError as exc:
                exc.add_note(
                    f"双臂循环间隔 {dt * 1000:.1f} ms，"
                    f"关节读写 {(before_grip - now) * 1000:.1f} ms，"
                    f"夹爪步骤 {(time.monotonic() - before_grip) * 1000:.1f} ms"
                )
                left, right = self._control.command_starts
                exc.add_note(
                    f"关节读取与计算 {(left - now) * 1000:.1f} ms，"
                    f"左臂发送 {(right - left) * 1000:.1f} ms，"
                    f"右臂发送 {(before_grip - right) * 1000:.1f} ms，"
                    f"关节段线程 CPU {arm_cpu * 1000:.1f} ms"
                )
                raise
        if time.monotonic() - now > TIMEOUT:
            raise ArmNotReady("影子模式控制周期超时")
        self._tick, self._previous = now, master

    def pause(self, stop: Event) -> HomeGripper | None:
        """保留控制权和重力前馈，等待已发出的左爪动作结束后恢复持位。"""
        self._control.check_home(stop, self._tick)
        self.active = False
        reset = None
        if self._grippers_active:
            self._gripper_sample = None
            self._drain_grippers(stop)
            reset = self._grippers.pause_for_home()
            self._control.check_home(stop, self._tick)
        self._restore_hold(self._control.last_targets, stop)
        return reset

    def resume(self, stop: Event) -> None:
        if self._grippers_active:
            self._grippers.resume_after_home()
        self._start_following(self._control.last_targets, stop)

    def finish(self) -> None:
        if not self.active:
            return
        self.active = False
        if self._grippers_active:
            self._drain_grippers()
        self._close_grippers()
        self._restore_hold(self._control.measure())

    def _restore_hold(self, target: Poses, stop: Event | None = None):
        for i in range(1, 51):
            now = time.monotonic()
            soft = self._soft * (1 - smooth_step(i / 50))
            self._control.drive(
                target, kp=10 - 8.5 * soft, kd=0.8 - 0.5 * soft, stop=stop
            )
            self._control.pause(now)
