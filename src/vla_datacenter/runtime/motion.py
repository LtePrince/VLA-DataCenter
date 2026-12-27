"""单个运动线程同步驱动左从臂、右主臂。任何异常都会使本次连接停止下发。"""

import math
import time
from collections.abc import Callable, Iterator
from contextlib import ExitStack, contextmanager
from threading import Event, RLock
from time import thread_time
from typing import Final

from vla_datacenter.configs import Side
from vla_datacenter.drivers.arm import (
    MARGIN_DEG,
    Arm,
    ArmNotReady,
    ArmSample,
)
from vla_datacenter.drivers.arm.control import ControlLease, control_session
from vla_datacenter.drivers.arm.home import LIMITS_DEG as WORK_LIMITS_DEG
from vla_datacenter.runtime.arm import ArmManager
from vla_datacenter.runtime.gripper_manager import GripperManager
from vla_datacenter.runtime.grippers import GripperPair
from vla_datacenter.runtime.home_gripper import HomeGripper
from vla_datacenter.runtime.joints import ALIGNMENT_HINT, aligned
from vla_datacenter.runtime.joints import MATCH_RAD as _MATCH
from vla_datacenter.runtime.joints import max_joint_distance as _distance
from vla_datacenter.runtime.readiness import motion_mode_issue

_PERIOD = 1 / 50
_TIMEOUT = 0.15
_TRACKING = math.radians(5)
_MARGIN = math.radians(MARGIN_DEG)
_HOME_SPEED = math.radians(15)
_ZERO = (0.0,) * 7
_Position = tuple[float, ...]
_Poses = dict[str, _Position]


def _require_motion_modes(samples: dict[Side, ArmSample]) -> None:
    for side, sample in samples.items():
        if issue := motion_mode_issue(side, sample.mode_feedback):
            label = "左臂" if side == "left" else "右臂"
            raise ArmNotReady(f"{label}反馈 {sample.mode_feedback}，{issue}")


def _smooth(fraction: float) -> float:
    # 五次插值，两端速度和加速度均为零，导数最大值为 1.875。
    u = max(0.0, min(1.0, fraction))
    return u**3 * (10 + u * (6 * u - 15))


def _home_progress(distance: float) -> Iterator[float]:
    """先平滑加速、长行程匀速、再对称减速。双臂使用同一进度。"""
    # 速度曲线 3u²-2u³ 的峰值导数为 1.5。加速度上限取 1 rad/s²。
    ramp = min(1.5 * _HOME_SPEED, math.sqrt(1.5 * distance))
    duration = max(2 * ramp, ramp + distance / _HOME_SPEED)
    count = math.ceil(duration / _PERIOD)
    # 取整只延长时间。积分速度得到位置，首尾速度和加速度均为 0。
    for i in range(1, count + 1):
        t = duration * min(i, count - i) / count
        if t < ramp:
            u = t / ramp
            travel = ramp * u**3 * (1 - u / 2)
        else:
            travel = t - ramp / 2
        progress = travel / (duration - ramp)
        yield progress if i * 2 <= count else 1 - progress


def _angles(values: list[float]) -> _Position:
    if len(values) != 7 or any(
        type(v) not in (int, float) or not math.isfinite(v) for v in values
    ):
        raise ArmNotReady("HOME 和途经点必须各有七个有效角度")
    return tuple(map(math.radians, values))


def _in_work_area(poses: _Poses) -> bool:
    return all(
        math.radians(lo) <= angle <= math.radians(hi)
        for q in poses.values()
        for angle, (lo, hi) in zip(q, WORK_LIMITS_DEG, strict=True)
    )


def _gravity():
    from vla_datacenter.drivers.arm.gravity import Gravity

    return Gravity()


class MotionPair:
    # 两侧采集连接共用同一策略，模式仅由操作员显式切换。
    SDK_AUTO_MOTION_MODE: Final = False

    def __init__(self, *, arms: ArmManager, grippers: GripperManager):
        self._arm_manager = arms
        self._gripper_manager = grippers
        self._lock = RLock()
        self._stack = ExitStack()
        self._arms: dict[Side, Arm] = {}
        self._leases: tuple[ControlLease, ...] = ()
        self._fault = False
        self._shadow = False
        self._first: float | None = None
        self._first_duration = 0.0
        self._pending: dict[Side, ArmSample] = {}
        self._confirmed = False
        self._last: _Poses = {}
        self._model = None
        self._gain = 0.0
        self._measurement: tuple[float, dict[Side, ArmSample]] | None = None
        self._grippers: GripperPair | None = None
        self._grippers_active = False
        self._gripper_sample: dict | None = None

    @property
    def gripper_snapshot(self) -> dict | None:
        snapshot = self._gripper_sample
        return None if snapshot is None else dict(snapshot)

    def _close_grippers(self):
        self._gripper_sample = None
        if self._grippers_active:
            self._grippers_active = False
            self._grippers.close(release=not self._fault)

    def _drain_grippers(self, stop: Event | None = None) -> None:
        """已发出的张开指令不可抢占，等待时按原周期维持双臂目标。"""

        def hold():
            now = time.monotonic()
            if now - self._tick >= _TIMEOUT:
                raise ArmNotReady("等待左夹爪期间双臂控制周期超时")
            self._drive(
                self._last,
                kp=10 - 8.5 * self._soft,
                kd=0.8 - 0.5 * self._soft,
                stop=stop,
            )
            self._tick = now
            self._pause(now)

        self._grippers.drain(hold)

    @property
    def ready(self) -> bool:
        return (
            self._shadow
            and not self._fault
            and self._confirmed
            and self._soft >= 1.0
            and (not self._grippers_active or self._grippers.ready)
            and time.monotonic() - self._tick < _TIMEOUT
        )

    def _verify(self):
        if self._fault or len(self._leases) != 2:
            raise ArmNotReady("双臂未就绪，请重新连接")
        for lease in self._leases:
            lease.verify()

    @contextmanager
    def _operation(self):
        with self._lock:
            try:
                self._verify()
                yield
            except BaseException as exc:
                self._fault = True
                try:
                    self._close_grippers()
                except Exception as cleanup:
                    # 前端只显示异常正文，卸力失败不能只记入日志。
                    raise ArmNotReady(f"{exc}。夹爪关闭异常，{cleanup}") from exc
                raise

    def reserve(self) -> None:
        """在应答启动请求前取得双锁，运动线程沿用这两个文件描述符。"""
        with self._lock:
            if self._leases:
                raise ArmNotReady("已取得双臂控制锁")
            channels = (arm.channel for arm in self._arm_manager.configs.values())
            self._leases = self._stack.enter_context(control_session(*channels))
            self._fault = False

    def open(self) -> None:
        with self._lock:
            if self._arms:
                raise ArmNotReady("双臂已连接")
            try:
                if not self._leases:
                    self.reserve()
                for side, config in self._arm_manager.configs.items():
                    lease = next(x for x in self._leases if x.channel == config.channel)
                    self._arms[side] = self._connect(side, lease)
                self._stationary()
            except BaseException:
                self.close()
                raise

    def _connect(self, side: Side, lease: ControlLease) -> Arm:
        self._verify()
        arm = self._arm_manager.create_driver(side)
        arm.open(lease=lease, manual_mode=not self.SDK_AUTO_MOTION_MODE)
        self._stack.callback(arm.close)
        self._verify()
        arm.verify_firmware()
        self._verify()
        return arm

    def close(self) -> None:
        with self._lock:
            try:
                try:
                    self._close_grippers()
                finally:
                    self._stack.close()
            finally:
                self._grippers = None
                self._leases = ()
                self._arms.clear()
                self._last.clear()
                self._measurement = None
                self._first = None
                self._pending.clear()
                self._shadow = self._confirmed = False
                self._gain = 0.0
                self._model = None

    def _stationary(self, *, hold_stop: Event | None = None) -> _Poses:
        """初次接管前被动观察，影子模式内回位时持续发送已确认的持位目标。"""
        deadline = time.monotonic() + 2
        first = None
        while time.monotonic() < deadline:
            tick = time.monotonic()
            self._verify()
            samples = {
                side: arm.poll(allow_unreached_j=side == "left")
                for side, arm in self._arms.items()
            }
            if any(s is None for s in samples.values()):
                if first or hold_stop is not None:
                    raise ArmNotReady("接管前反馈中断")
                time.sleep(_PERIOD)
                continue
            _require_motion_modes(samples)
            if first is None:
                first = samples
                start = time.monotonic()
            else:
                if any(
                    _distance(s.angles, first[k].angles) > math.radians(0.5)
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
                self._drive(self._last, stop=hold_stop)
            self._pause(tick)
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
            f"双臂反馈确认超时（{_TIMEOUT * 1000:.0f} ms），" + "，".join(details)
        )
        if notes:
            error.add_note(
                f"首轮耗时 {self._first_duration * 1000:.1f} ms，"
                "最近采到的状态帧相对首轮发完时间为 " + "，".join(notes)
            )
        return error

    def _measure_samples(self) -> dict[Side, ArmSample]:
        self._verify()
        samples = {
            side: arm.sample(allow_unreached_j=side == "left")
            for side, arm in self._arms.items()
        }
        _require_motion_modes(samples)
        if self._first is not None and not self._confirmed:
            if all(s.status_time > self._first for s in samples.values()):
                self._confirmed = True
                self._pending.clear()
            else:
                self._pending = samples
                if time.time() - self._first >= _TIMEOUT:
                    raise self._confirmation_timeout()
        self._measurement = (min(s.oldest_time for s in samples.values()), samples)
        return samples

    def _measure(self) -> _Poses:
        return {side: s.angles for side, s in self._measure_samples().items()}

    def feedback_snapshot(self) -> dict[Side, ArmSample]:
        """录制保留同一轮反馈的角度和原始时间戳，避免分两次取样。"""
        if self._lock.acquire(blocking=False):
            try:
                with self._operation():
                    samples = self._measure_samples()
            finally:
                self._lock.release()
        else:
            cached = self._measurement
            if (
                self._fault
                or cached is None
                or not 0 <= time.time() - cached[0] <= _TIMEOUT
            ):
                raise ArmNotReady("暂无新鲜双臂快照")
            samples = cached[1]
        return samples.copy()

    def snapshot(self) -> dict[str, list[float]]:
        return {side: list(s.angles) for side, s in self.feedback_snapshot().items()}

    def _gravity_load(self, right: _Position) -> _Position:
        load = tuple(float(x) for x in self._model.torque(right))
        if len(load) != 7 or any(not -16 <= x <= 16 for x in load):
            raise ArmNotReady("主臂重力补偿超出 MIT 范围")
        return load

    def _drive(
        self,
        targets: _Poses,
        *,
        kp: float = 10.0,
        kd: float = 0.8,
        stop: Event | None = None,
        before_send: Callable[[], None] | None = None,
        retreat: bool = False,
    ) -> _Poses:
        started = time.monotonic()
        effort = _ZERO
        if self._gain:
            effort = tuple(x * self._gain for x in self._gravity_load(targets["right"]))
        measured = self._measure()
        oldest = self._measurement[0]
        for side, arm in self._arms.items():
            arm.validate_target(targets[side], 0.0 if retreat else _MARGIN)
            if _distance(measured[side], targets[side]) > _TRACKING:
                raise ArmNotReady(f"{arm.channel} 跟踪偏差超过 5°")

        def check():
            if stop is not None and stop.is_set():
                raise ArmNotReady("回 HOME 已取消")
            self._verify()
            if time.monotonic() - started > _TIMEOUT:
                raise ArmNotReady("双臂控制周期超时")
            if not 0 <= time.time() - oldest <= _TIMEOUT:
                raise ArmNotReady("双臂反馈过期")

        if before_send is not None:
            # 两臂测量与目标均通过后才能补读。两臂发包之间不插入串口操作。
            try:
                before_send()
            except RuntimeError as exc:
                exc.add_note("双臂指令发送前夹爪检查失败，本轮未下发关节目标")
                raise
        left_start = time.monotonic()
        self._arms["left"].command(targets["left"], check=check)
        right_start = time.monotonic()
        self._arms["right"].command(
            targets["right"], check=check, kp=kp, kd=kd, torque=effort
        )
        self._command_starts = left_start, right_start
        if self._first is None:
            self._first = time.time()
            self._first_duration = time.monotonic() - started
        self._last = targets
        return measured

    @staticmethod
    def _pause(start: float):
        elapsed = time.monotonic() - start
        if elapsed > _TIMEOUT:
            raise ArmNotReady("双臂控制周期超时")
        time.sleep(max(0.0, _PERIOD - elapsed))

    def _establish(
        self, q: _Poses, stop: Event | None = None, *, retreat: bool = False
    ):
        self._first = None
        self._pending.clear()
        self._confirmed = False
        deadline = time.monotonic() + _TIMEOUT
        while not self._confirmed:
            start = time.monotonic()
            if start >= deadline:
                raise self._confirmation_timeout()
            self._drive(q, stop=stop, retreat=retreat)
            self._pause(start)

    def _segment(self, goal: _Position, stop: Event, *, retreat: bool = False):
        origin = self._last
        distance = max(_distance(q, goal) for q in origin.values())
        if not retreat and distance <= math.radians(0.1):
            return
        for scale in _home_progress(distance):
            start = time.monotonic()
            self._drive(
                {
                    k: tuple(x + (y - x) * scale for x, y in zip(q, goal, strict=True))
                    for k, q in origin.items()
                },
                stop=stop,
                retreat=retreat,
            )
            self._pause(start)
        deadline = time.monotonic() + 1.5
        stable = None
        while time.monotonic() < deadline:
            start = time.monotonic()
            actual = self._drive(self._last, stop=stop)
            if all(_distance(q, goal) <= _MATCH for q in actual.values()) and (
                not retreat or _in_work_area(actual)
            ):
                if stable is None:
                    stable = start
                elif start - stable >= 0.16:
                    return
            else:
                stable = None
            self._pause(start)
        raise ArmNotReady("未到达目标位置，停止后续轨迹")

    def home(
        self,
        home_deg: list[float],
        via_deg: list[float],
        stop: Event,
        *,
        resume_shadow: bool = False,
    ) -> None:
        with self._lock:
            if self._shadow != resume_shadow or (resume_shadow and not self.ready):
                raise ArmNotReady("影子模式与回位确认不符或尚未就绪")
            self._home(home_deg, via_deg, stop)

    def _check_home(self, stop: Event, since: float | None = None):
        if stop.is_set():
            raise ArmNotReady("回 HOME 已取消")
        self._verify()
        if since is not None and not 0 <= time.monotonic() - since < _TIMEOUT:
            raise ArmNotReady("回 HOME 双臂控制周期超时")

    def _open_at_home(self, reset: HomeGripper, goal: _Position, stop: Event):
        """仅在确认到位后张开左爪，期间持续驱动双臂持位。"""
        last = self._command_starts[0]
        while True:
            self._check_home(stop, last)
            last = time.monotonic()
            measured = self._drive(self._last, stop=stop)
            if any(_distance(q, goal) > _MATCH for q in measured.values()):
                raise ArmNotReady("双臂偏离 HOME，停止张开左夹爪")
            self._check_home(stop, last)
            done = reset.step(lambda: self._check_home(stop, last))
            self._check_home(stop, last)
            self._pause(last)
            if done:
                self._check_home(stop, last)
                return

    def _home(self, home_deg: list[float], via_deg: list[float], stop: Event) -> None:
        with self._operation(), ExitStack() as resources:
            goal, via = _angles(home_deg), _angles(via_deg)
            for arm in self._arms.values():
                arm.validate_target(goal, _MARGIN)
                arm.validate_target(via, _MARGIN)
            resuming = self._shadow
            reset = None
            self._check_home(stop, self._tick if resuming else None)
            if resuming:
                self._shadow = False
                if self._grippers_active:
                    self._gripper_sample = None
                    self._drain_grippers(stop)
                    reset = self._grippers.pause_for_home()
                    self._check_home(stop, self._tick)
                # 沿用最后一轮的双臂目标和右臂重力前馈，逐步恢复持位刚度。
                self._restore_hold(self._last, stop)
            else:
                reset = resources.enter_context(
                    self._gripper_manager.open_home_release(
                        lambda: self._check_home(stop)
                    )
                )
                self._check_home(stop)
            current = self._stationary(hold_stop=stop if resuming else None)
            self._check_home(stop)
            # 仅独立回位的原位持位和首段插值可从 2° 余量区起步。
            # 途经点和 HOME 均已校验，首段各轴从实测角单调移向工作区内。
            retreat = not resuming and not _in_work_area(current)
            near = all(_distance(q, goal) <= _MATCH for q in current.values())
            if (
                reset is not None
                or resuming
                or retreat
                or not all(
                    _distance(q, goal) <= math.radians(0.1) for q in current.values()
                )
            ):
                self._establish(
                    self._last if resuming else current, stop, retreat=retreat
                )
                if not near:
                    self._segment(via, stop, retreat=retreat)
                    retreat = False
                self._segment(goal, stop, retreat=retreat)
            if reset is not None or resuming:
                current = self._stationary(hold_stop=stop)
                if any(_distance(q, goal) > _MATCH for q in current.values()):
                    raise ArmNotReady("回 HOME 后未稳定在目标位置，已停止后续动作")
                self._check_home(stop)
            if reset is not None:
                self._open_at_home(reset, goal, stop)
            if resuming:
                if reset is not None:
                    current = self._stationary(hold_stop=stop)
                    if any(_distance(q, goal) > _MATCH for q in current.values()):
                        raise ArmNotReady("左爪张开后双臂偏离 HOME，已停止影子模式")
                if not aligned(current["left"], current["right"]):
                    raise ArmNotReady("回 HOME 后双臂未对齐，已停止影子模式")
                if stop.is_set():
                    raise ArmNotReady("回 HOME 已取消")
                if self._grippers_active:
                    self._grippers.resume_after_home()
                self._start_following(self._last, stop)

    def prepare_shadow(self) -> None:
        with self._operation():
            if self._shadow:
                raise ArmNotReady("影子模式已启动")
            if self._model is None:
                self._model = _gravity()
            if self._grippers is None:
                self._grippers = self._gripper_manager.create_pair(
                    self._arms["right"], self._verify
                )
            if self._grippers is not None:
                self._grippers_active = True
                self._grippers.open()
            current = self._stationary()
            if not aligned(current["left"], current["right"]):
                raise ArmNotReady(ALIGNMENT_HINT)
            self._start_following(current)

    def _start_following(self, target: _Poses, stop: Event | None = None):
        self._gravity_load(target["right"])
        self._establish(target, stop)
        self._previous = self._measure()["right"]
        self._began = time.monotonic()
        self._tick = self._began - _PERIOD
        self._start = target["right"]
        self._gain_start = self._gain
        self._soft = 0.0
        self._shadow = True

    def step(self) -> None:
        with self._operation():
            if not self._shadow:
                raise ArmNotReady("影子模式未就绪")
            now = time.monotonic()
            cpu_start = thread_time()
            dt = now - self._tick
            if not 0 <= dt <= _TIMEOUT:
                raise ArmNotReady("影子模式控制循环超时")
            current = self._measure()
            master = current["right"]
            if _distance(master, self._previous) > 2 * max(dt, 0.001):
                raise ArmNotReady("主臂移动过快")
            age = now - self._began
            self._gain = self._gain_start + (1 - self._gain_start) * _smooth(age / 2)
            self._soft = _smooth((age - 2) / 3)
            matching_grip = self._grippers_active and not self._grippers.ready
            if (age < 5 or matching_grip) and _distance(master, self._start) > _MATCH:
                raise ArmNotReady("主臂柔顺过渡期间偏移过大")
            if _distance(master, current["left"]) > math.radians(15):
                raise ArmNotReady("主从臂位置偏差过大")
            max_delta = min(dt, _PERIOD) * (0.3 if age < 1.5 else 1.0)
            follower = tuple(
                x + max(-max_delta, min(y - x, max_delta))
                for x, y in zip(self._last["left"], master, strict=True)
            )
            self._drive(
                # 夹爪对位期间只维持双臂起始目标，不提前跟随右臂动作。
                self._last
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
                    left, right = self._command_starts
                    exc.add_note(
                        f"关节读取与计算 {(left - now) * 1000:.1f} ms，"
                        f"左臂发送 {(right - left) * 1000:.1f} ms，"
                        f"右臂发送 {(before_grip - right) * 1000:.1f} ms，"
                        f"关节段线程 CPU {arm_cpu * 1000:.1f} ms"
                    )
                    raise
            if time.monotonic() - now > _TIMEOUT:
                raise ArmNotReady("影子模式控制周期超时")
            self._tick, self._previous = now, master

    def finish_shadow(self) -> None:
        with self._operation():
            if not self._shadow:
                return
            self._shadow = False
            if self._grippers_active:
                self._drain_grippers()
            self._close_grippers()
            self._restore_hold(self._measure())

    def _restore_hold(self, target: _Poses, stop: Event | None = None):
        for i in range(1, 51):
            now = time.monotonic()
            soft = self._soft * (1 - _smooth(i / 50))
            self._drive(target, kp=10 - 8.5 * soft, kd=0.8 - 0.5 * soft, stop=stop)
            self._pause(now)
