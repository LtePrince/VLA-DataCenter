"""单次连接共用的反馈确认、双臂 MIT 控制与重力补偿。"""

import math
import time
from collections.abc import Callable, Mapping
from threading import Event

from vla_datacenter.configs import Side
from vla_datacenter.drivers.arm import Arm, ArmNotReady, ArmSample
from vla_datacenter.runtime.arm.feedback import max_joint_distance
from vla_datacenter.runtime.arm.readiness import motion_mode_issue
from vla_datacenter.types.nero import MARGIN_DEG

from .trajectory import PERIOD, Poses, Position

TIMEOUT = 0.15
_TRACKING = math.radians(5)
MARGIN = math.radians(MARGIN_DEG)
_ZERO = (0.0,) * 7


def _require_motion_modes(samples: dict[Side, ArmSample]) -> None:
    for side, sample in samples.items():
        if issue := motion_mode_issue(side, sample.mode_feedback):
            label = "左臂" if side == "left" else "右臂"
            raise ArmNotReady(f"{label}反馈 {sample.mode_feedback}，{issue}")


def _gravity():
    from .gravity import Gravity

    return Gravity()


class MotionControl:
    """由 MotionPair 在持有双臂控制权期间调用，不另建连接或线程。"""

    def __init__(self, arms: Mapping[Side, Arm], verify: Callable[[], None]):
        self._arms = arms
        self.verify = verify
        self.reset()

    def reset(self) -> None:
        self._first: float | None = None
        self._first_duration = 0.0
        self._pending: dict[Side, ArmSample] = {}
        self.confirmed = False
        self.last_targets: Poses = {}
        self._model = None
        self.gravity_gain = 0.0
        self._measurement: tuple[float, dict[Side, ArmSample]] | None = None

    def prepare_gravity(self) -> None:
        if self._model is None:
            self._model = _gravity()

    def validate_home(self, goal: Position, via: Position) -> None:
        for arm in self._arms.values():
            arm.validate_target(goal, MARGIN)
            arm.validate_target(via, MARGIN)

    def stationary(self, *, hold_stop: Event | None = None) -> Poses:
        """初次接管前被动观察，影子模式内回位时持续发送已确认的持位目标。"""
        deadline = time.monotonic() + 2
        first = None
        while time.monotonic() < deadline:
            tick = time.monotonic()
            self.verify()
            samples = {
                side: arm.poll(allow_unreached_j=side == "left")
                for side, arm in self._arms.items()
            }
            if any(s is None for s in samples.values()):
                if first or hold_stop is not None:
                    raise ArmNotReady("接管前反馈中断")
                time.sleep(PERIOD)
                continue
            _require_motion_modes(samples)
            if first is None:
                first = samples
                start = time.monotonic()
            else:
                if any(
                    max_joint_distance(s.angles, first[k].angles) > math.radians(0.5)
                    for k, s in samples.items()
                ):
                    raise ArmNotReady("接管前检测到关节移动")
                if time.monotonic() - start >= 0.2 and all(
                    new > old
                    for k, s in samples.items()
                    for new, old in zip(
                        s.angle_times, first[k].angle_times, strict=True
                    )
                ):
                    return {k: s.angles for k, s in samples.items()}
            if hold_stop is not None:
                self.hold(stop=hold_stop)
            self.pause(tick)
        raise ArmNotReady("等待双臂持续、完整的反馈超时")

    def _confirmation_timeout(self) -> ArmNotReady:
        # 仅解释控制周期内已经读到的反馈，超时后不再发送或补读。
        details = []
        notes = []
        for side, arm in self._arms.items():
            label = "左臂" if side == "left" else "右臂"
            sample = self._pending.get(side)
            if self._first is None or sample is None:
                details.append(f"{label}未采到状态")
                continue
            delay = sample.status_time - self._first
            mode = sample.mode_feedback
            if delay <= 0:
                details.append(f"{label}无新状态（上次 {mode}）")
            else:
                details.append(f"{label}已确认")
            notes.append(f"{arm.channel} {mode} {delay * 1000:+.1f} ms")
        error = ArmNotReady(
            f"双臂反馈确认超时（{TIMEOUT * 1000:.0f} ms），" + "，".join(details)
        )
        if notes:
            error.add_note(
                f"首轮耗时 {self._first_duration * 1000:.1f} ms，"
                "最近采到的状态帧相对首轮发完时间为 " + "，".join(notes)
            )
        return error

    def measure_samples(self) -> dict[Side, ArmSample]:
        self.verify()
        samples = {
            side: arm.sample(allow_unreached_j=side == "left")
            for side, arm in self._arms.items()
        }
        _require_motion_modes(samples)
        if self._first is not None and not self.confirmed:
            if all(s.status_time > self._first for s in samples.values()):
                self.confirmed = True
                self._pending.clear()
            else:
                self._pending = samples
                if time.time() - self._first >= TIMEOUT:
                    raise self._confirmation_timeout()
        self._measurement = (min(s.oldest_time for s in samples.values()), samples)
        return samples

    def measure(self) -> Poses:
        return {side: s.angles for side, s in self.measure_samples().items()}

    def cached_samples(self) -> dict[Side, ArmSample]:
        cached = self._measurement
        if cached is None or not 0 <= time.time() - cached[0] <= TIMEOUT:
            raise ArmNotReady("暂无新鲜双臂快照")
        return cached[1]

    def gravity_load(self, right: Position) -> Position:
        load = tuple(float(x) for x in self._model.torque(right))
        if len(load) != 7 or any(not -16 <= x <= 16 for x in load):
            raise ArmNotReady("主臂重力补偿超出 MIT 范围")
        return load

    def hold(
        self, *, stop: Event | None = None, kp: float = 10.0, kd: float = 0.8
    ) -> Poses:
        """沿用上一轮双臂目标，继续读取反馈并检查跟踪偏差。"""
        return self.drive(self.last_targets, kp=kp, kd=kd, stop=stop)

    def drive(
        self,
        targets: Poses,
        *,
        kp: float = 10.0,
        kd: float = 0.8,
        stop: Event | None = None,
        before_send: Callable[[], None] | None = None,
        retreat: bool = False,
    ) -> Poses:
        started = time.monotonic()
        effort = _ZERO
        if self.gravity_gain:
            effort = tuple(
                x * self.gravity_gain for x in self.gravity_load(targets["right"])
            )
        measured = self.measure()
        oldest = self._measurement[0]
        for side, arm in self._arms.items():
            arm.validate_target(targets[side], 0.0 if retreat else MARGIN)
            if max_joint_distance(measured[side], targets[side]) > _TRACKING:
                raise ArmNotReady(f"{arm.channel} 跟踪偏差超过 5°")

        def check():
            if stop is not None and stop.is_set():
                raise ArmNotReady("回 HOME 已取消")
            self.verify()
            if time.monotonic() - started > TIMEOUT:
                raise ArmNotReady("双臂控制周期超时")
            if not 0 <= time.time() - oldest <= TIMEOUT:
                raise ArmNotReady("双臂反馈过期")

        if before_send is not None:
            # 两臂测量与目标均通过后才能补读。两臂发包之间不插入串口操作。
            try:
                before_send()
            except RuntimeError as exc:
                exc.add_note("双臂指令发送前夹爪检查失败，本轮未下发关节目标")
                raise
        left_start = time.monotonic()
        self._arms["left"].move_mit(targets["left"], check=check)
        right_start = time.monotonic()
        self._arms["right"].move_mit(
            targets["right"], check=check, kp=kp, kd=kd, torque=effort
        )
        self.command_starts = left_start, right_start
        if self._first is None:
            self._first = time.time()
            self._first_duration = time.monotonic() - started
        self.last_targets = targets
        return measured

    @staticmethod
    def pause(start: float):
        elapsed = time.monotonic() - start
        if elapsed > TIMEOUT:
            raise ArmNotReady("双臂控制周期超时")
        time.sleep(max(0.0, PERIOD - elapsed))

    def establish(self, q: Poses, stop: Event | None = None, *, retreat: bool = False):
        self._first = None
        self._pending.clear()
        self.confirmed = False
        deadline = time.monotonic() + TIMEOUT
        while not self.confirmed:
            start = time.monotonic()
            if start >= deadline:
                raise self._confirmation_timeout()
            self.drive(q, stop=stop, retreat=retreat)
            self.pause(start)

    def check_home(self, stop: Event, since: float | None = None):
        if stop.is_set():
            raise ArmNotReady("回 HOME 已取消")
        self.verify()
        if since is not None and not 0 <= time.monotonic() - since < TIMEOUT:
            raise ArmNotReady("回 HOME 双臂控制周期超时")
