"""执行独立回 HOME 和影子模式内的暂停、回位、张开与恢复。"""

import math
import time
from contextlib import ExitStack
from threading import Event

from vla_datacenter.drivers.arm import ArmNotReady
from vla_datacenter.drivers.arm.home import LIMITS_DEG as WORK_LIMITS_DEG
from vla_datacenter.runtime.arm.feedback import MATCH_RAD, aligned, max_joint_distance
from vla_datacenter.runtime.gripper import GripperManager, HomeGripper

from .control import MotionControl
from .shadow import ShadowController
from .trajectory import Poses, Position, home_progress, interpolate


def _angles(values: list[float]) -> Position:
    if len(values) != 7 or any(
        type(v) not in (int, float) or not math.isfinite(v) for v in values
    ):
        raise ArmNotReady("HOME 和途经点必须各有七个有效角度")
    return tuple(map(math.radians, values))


def _in_work_area(poses: Poses) -> bool:
    return all(
        math.radians(lo) <= angle <= math.radians(hi)
        for q in poses.values()
        for angle, (lo, hi) in zip(q, WORK_LIMITS_DEG, strict=True)
    )


class HomeController:
    def __init__(self, control: MotionControl, grippers: GripperManager):
        self._control = control
        self._gripper_manager = grippers

    def move_segment(self, goal: Position, stop: Event, *, retreat: bool = False):
        origin = self._control.last_targets
        distance = max(max_joint_distance(q, goal) for q in origin.values())
        if not retreat and distance <= math.radians(0.1):
            return
        for scale in home_progress(distance):
            start = time.monotonic()
            self._control.drive(
                interpolate(origin, goal, scale), stop=stop, retreat=retreat
            )
            self._control.pause(start)
        deadline = time.monotonic() + 1.5
        stable = None
        while time.monotonic() < deadline:
            start = time.monotonic()
            actual = self._control.hold(stop=stop)
            if all(
                max_joint_distance(q, goal) <= MATCH_RAD for q in actual.values()
            ) and (not retreat or _in_work_area(actual)):
                if stable is None:
                    stable = start
                elif start - stable >= 0.16:
                    return
            else:
                stable = None
            self._control.pause(start)
        raise ArmNotReady("未到达目标位置，停止后续轨迹")

    def _open_at_home(self, reset: HomeGripper, goal: Position, stop: Event):
        """仅在确认到位后张开左爪，期间持续驱动双臂持位。"""
        last = self._control.command_starts[0]
        while True:
            self._control.check_home(stop, last)
            last = time.monotonic()
            measured = self._control.hold(stop=stop)
            if any(max_joint_distance(q, goal) > MATCH_RAD for q in measured.values()):
                raise ArmNotReady("双臂偏离 HOME，停止张开左夹爪")
            self._control.check_home(stop, last)
            done = reset.step(lambda: self._control.check_home(stop, last))
            self._control.check_home(stop, last)
            self._control.pause(last)
            if done:
                self._control.check_home(stop, last)
                return

    def execute(
        self,
        home_deg: list[float],
        via_deg: list[float],
        stop: Event,
        *,
        shadow: ShadowController | None = None,
    ) -> None:
        goal, via = _angles(home_deg), _angles(via_deg)
        self._control.validate_home(goal, via)
        resuming = shadow is not None
        with ExitStack() as resources:
            if shadow is not None:
                reset = shadow.pause(stop)
            else:
                self._control.check_home(stop)
                reset = resources.enter_context(
                    self._gripper_manager.open_home_release(
                        lambda: self._control.check_home(stop)
                    )
                )
                self._control.check_home(stop)
            current = self._control.stationary(hold_stop=stop if resuming else None)
            self._control.check_home(stop)
            # 仅独立回位的原位持位和首段插值可从 2° 余量区起步。
            # 途经点和 HOME 均已校验，首段各轴从实测角单调移向工作区内。
            retreat = not resuming and not _in_work_area(current)
            near = all(
                max_joint_distance(q, goal) <= MATCH_RAD for q in current.values()
            )
            if (
                reset is not None
                or resuming
                or retreat
                or not all(
                    max_joint_distance(q, goal) <= math.radians(0.1)
                    for q in current.values()
                )
            ):
                self._control.establish(
                    self._control.last_targets if resuming else current,
                    stop,
                    retreat=retreat,
                )
                if not near:
                    self.move_segment(via, stop, retreat=retreat)
                    retreat = False
                self.move_segment(goal, stop, retreat=retreat)
            if reset is not None or resuming:
                current = self._control.stationary(hold_stop=stop)
                if any(
                    max_joint_distance(q, goal) > MATCH_RAD for q in current.values()
                ):
                    raise ArmNotReady("回 HOME 后未稳定在目标位置，已停止后续动作")
                self._control.check_home(stop)
            if reset is not None:
                self._open_at_home(reset, goal, stop)
            if shadow is not None:
                if reset is not None:
                    current = self._control.stationary(hold_stop=stop)
                    if any(
                        max_joint_distance(q, goal) > MATCH_RAD
                        for q in current.values()
                    ):
                        raise ArmNotReady("左爪张开后双臂偏离 HOME，已停止影子模式")
                if not aligned(current["left"], current["right"]):
                    raise ArmNotReady("回 HOME 后双臂未对齐，已停止影子模式")
                if stop.is_set():
                    raise ArmNotReady("回 HOME 已取消")
                shadow.resume(stop)
