"""主从夹爪的同步采样、对位和限速跟随，在双臂运动线程中运行。"""

import logging
import time
from collections.abc import Callable
from contextlib import ExitStack

from vla_datacenter.configs.gripper import (
    Calibration,
    GripperConfig,
    load_gripper_config,
)
from vla_datacenter.drivers.arm import Arm
from vla_datacenter.drivers.gripper import (
    FollowerGripper,
    MasterGripper,
    MasterSample,
    ServoState,
    ST3215Gripper,
)
from vla_datacenter.runtime.devices import open_devices

_PERIOD = 0.035  # 在 50 Hz 运动线程中每两轮采样一次
_STALE = 0.1
_MAX_PREFLIGHT_GAP = 0.15  # 与双臂循环时限一致，超出时不能继续等待。
_log = logging.getLogger(__name__)
_SETTLE = 5.0  # 双臂柔顺过渡期间只观察对位
_DELTA = 3  # 静止容差、目标死区和普通模式的步长
_MAX_LAG = 2 * _DELTA
_MAX_LEAD = 32  # 快速跟随始终基于本轮实测位置，2080 约 7.2 mm
_JUMP_DEG = 10.0
_CATCH_UP_S = 0.1  # 暂停推进左爪目标，等待下一轮实测。不能阻塞双臂线程。


def create_gripper_pair(
    right_arm: Arm, check: Callable[[], None]
) -> "GripperPair | None":
    config = load_gripper_config()
    if config is None:
        return None
    master = right_arm.create_master_gripper(check)
    follower = ST3215Gripper(
        config.port,
        config.servo_id,
        master.check,
        follow=config.mode == "follow",
        managed=config.manage_follower,
        position_enables_torque=config.position_enables_torque,
    )
    return GripperPair(master, follower, config)


class GripperPair:
    def __init__(
        self, master: MasterGripper, follower: FollowerGripper, config: GripperConfig
    ):
        self.master = master
        self.follower = follower
        self._config = config
        self._devices: ExitStack | None = None
        self._reset()

    def _reset(self, *, goal: int | None = None) -> None:
        self._snapshot: dict = {}
        self._started = None
        self._last = 0.0
        self._last_step = 0.0
        self._restarted = False
        self._goal = goal
        self._aligned_target = None
        self._engaged = False
        self._paused = False
        self._ready = False
        self._anchor: int | None = None
        self._lag_since: float | None = None
        self._progress: tuple[float, int] | None = None
        self._jump_from: float | None = None

    @property
    def ready(self) -> bool:
        return self._ready

    def _check_config(self) -> None:
        if self._config != load_gripper_config():
            raise RuntimeError("夹爪配置已变更，请重新连接双臂")

    def open(self) -> None:
        if self._devices is not None:
            raise RuntimeError("夹爪已经打开")
        self._check_config()
        try:
            self._devices = ExitStack()
            self._devices.enter_context(open_devices(self.master, self.follower))
            deadline = time.monotonic() + 0.22
            previous = time.time()
            for _ in range(2):
                self.master.wait_for_update(previous, deadline)
                self._sample(aligned=True)
                previous = self._snapshot["master_timestamp"]
                time.sleep(0.01)
        except BaseException:
            self.close()
            raise

    def close(self) -> None:
        devices, self._devices = self._devices, None
        self._reset()
        if devices is not None:
            devices.close()

    def pause_for_home(self) -> None:
        if not self.ready:
            raise RuntimeError("夹爪未就绪，不能暂停跟随回 HOME")
        try:
            self._check_config()
            if not 0 <= time.monotonic() - self._last <= _STALE:
                raise RuntimeError("夹爪控制周期超时")
            self._sample(aligned=True)
            if self._engaged:
                self.follower.release()
                self.master.check()
                if not 0 <= time.time() - self._snapshot["master_timestamp"] <= _STALE:
                    raise RuntimeError("左夹爪卸力后主端反馈已过期")
            # 保留排他连接和上次目标，恢复时仍能识别回位期间的外部改写。
            self._reset(goal=self._goal)
            self._paused = True
        except BaseException:
            self.close()
            raise

    def resume_after_home(self) -> None:
        if not self._paused:
            raise RuntimeError("夹爪未暂停，不能恢复跟随")
        try:
            self._check_config()
            # SDK 持续接收反馈。此处只读一次，首次 step 再开始完整对位计时。
            self._sample(aligned=True)
            self._paused = False
        except BaseException:
            self.close()
            raise

    def step(self) -> dict:
        if self._devices is None:
            raise RuntimeError("夹爪未连接")
        if self._paused:
            raise RuntimeError("回 HOME 期间夹爪已暂停")
        try:
            entered = time.monotonic()
            self.master.check()
            now = time.monotonic()
            step_gap = entered - self._last_step
            self._last_step = entered
            if self._started is None:
                self._started = now
            else:
                gap = now - self._last
                if not 0 <= gap <= _STALE:
                    preflight = self._config.manage_follower and not self._engaged
                    timing = (
                        f"采样间隔 {gap * 1000:.1f} ms，"
                        f"调用间隔 {step_gap * 1000:.1f} ms，"
                        f"连接检查 {(now - entered) * 1000:.1f} ms"
                    )
                    if not (
                        preflight
                        and not self._restarted
                        and _STALE < gap <= _MAX_PREFLIGHT_GAP
                    ):
                        error = RuntimeError(
                            f"夹爪控制周期超时（采样间隔 {gap * 1000:.1f} ms）"
                        )
                        error.add_note(timing)
                        raise error
                    # 只在左爪仍卸力时重做一次完整观察。保留初始位置、
                    # 原目标和上帧反馈，继续检查是否被移动或被外部改写。
                    self._restarted = True
                    self._started = now
                    _log.warning("夹爪尚未使能，重新检查静止对位，%s", timing)
                if gap < _PERIOD:
                    return dict(self._snapshot)
            aligned = now - self._started < _SETTLE
            self._sample(aligned=aligned)
            self._ready = not aligned
            return dict(self._snapshot)
        except BaseException:
            self.close()
            raise

    def _sample(self, *, aligned: bool):
        start = time.monotonic()
        state = self.follower.read()
        sampled_at = time.time()
        feedback = self.master.read()
        if not 0 <= time.monotonic() - start < _PERIOD:
            raise RuntimeError("主从夹爪采样超时")
        stamp, angle = feedback.timestamp, feedback.angle_deg
        force, status = feedback.force_n, feedback.status
        cal = self._config.calibration
        command = None
        if self._config.mode == "follow":
            expected_status = 0xC0 if cal.master_homed else 0x40
            if status != expected_status:
                raise RuntimeError(f"右夹爪使能或归零状态与标定不符（0x{status:02X}）")
            if abs(force) > 1:
                raise RuntimeError(f"右夹爪受力异常（{force:.3f} N）")
            fast = self._config.fast_follow and self.ready and not aligned
            fresh = self._is_new_frame(feedback, aligned=aligned, fast=fast)

            def ready():
                if (
                    not 0 <= time.monotonic() - start < _PERIOD
                    or not 0 <= time.time() - stamp <= _STALE
                ):
                    raise RuntimeError("夹爪读数过期")

            target = cal.target(angle)
            spring = self._config.master_spring
            if (
                spring
                and (aligned or not self.ready)
                and abs(spring.rest_deg - angle) > 1
            ):
                raise RuntimeError("请松开右夹爪，将开度恢复至示教休止位")
            takeover = self._config.manage_follower and not self._engaged
            self._validate_follower(cal, state, target if takeover else None)
            if takeover:
                self._check_unloaded(state, target)
                if not aligned:
                    self.follower.engage(state, ready)
                    ready()
                    self._goal = state.position
                    before = state
                    state = self.follower.read()
                    sampled_at = time.time()
                    state.check_hold(before, require_enabled=True)
                    self._validate_follower(cal, state)
                    ready()
                    self._engaged = True
            else:
                if not state.enabled:
                    raise RuntimeError("左夹爪未使能，已停止跟随")
                if fast:
                    self._check_progress(state)
                if fresh and (not fast or self._confirmed_angle(angle)):
                    command = self._follow(target, state, aligned, ready)
            if (
                fresh
                and spring
                and not aligned
                and (not self._config.manage_follower or self._engaged)
            ):
                # 只在左端已经确认接管后回弹，左端目标始终来自实测角度。
                self.master.spring(spring.command_deg, spring.force_n, ready)
        self._last = start
        self._snapshot = {
            "mode": self._config.mode,
            "master_timestamp": stamp,
            "master_deg": angle,
            "master_force_n": force,
            "master_status": status,
            "follower_timestamp": sampled_at,
            "follower_count": state.position,
            "follower_goal": state.goal,
            "follower_offset_raw": state.offset,
            "follower_mm": (
                cal.width(state.position)
                if cal
                and cal.offset_raw == state.offset
                and cal.closed_count <= state.position <= cal.open_count
                else None
            ),
            "follower_enabled": state.enabled,
            "follower_torque_limit": state.torque,
            "follower_voltage_v": state.voltage,
            "follower_temperature_c": state.temperature,
            "command_count": command,
        }

    def _is_new_frame(self, sample: MasterSample, *, aligned: bool, fast: bool) -> bool:
        if not self._snapshot:
            return True
        last = self._snapshot
        dt = sample.timestamp - last["master_timestamp"]
        if dt < 0:
            raise RuntimeError(f"主夹爪反馈时间倒退 {-dt * 1000:.1f} ms")
        if dt == 0 and not aligned:
            if fast and (
                sample.angle_deg == last["master_deg"]
                and sample.force_n == last["master_force_n"]
                and sample.status == last["master_status"]
            ):
                # SDK 仍缓存上一帧。继续检查从端，禁止重复写入或确认跳变。
                return False
            raise RuntimeError("主夹爪反馈时间戳未更新")
        if not fast and abs(sample.angle_deg - last["master_deg"]) > _JUMP_DEG:
            raise RuntimeError(
                f"主夹爪角度跳变（{last['master_deg']:.2f}° → "
                f"{sample.angle_deg:.2f}°，间隔 {dt * 1000:.1f} ms）"
            )
        return True

    def _confirmed_angle(self, angle: float) -> bool:
        """快速开合可跨越 10°。大变化需两帧落在原角度同侧，孤立尖峰不驱动。"""
        previous = self._snapshot["master_deg"]
        origin = previous if self._jump_from is None else self._jump_from
        if abs(angle - origin) <= _JUMP_DEG or (
            self._jump_from is not None and (previous - origin) * (angle - origin) > 0
        ):
            self._jump_from = None
            return True
        self._jump_from = origin
        return False

    def _validate_follower(
        self, cal: Calibration, state: ServoState, initial_target: int | None = None
    ) -> None:
        if (
            not 0 < state.torque <= cal.max_torque_pct * 10
            or not cal.min_voltage_v <= state.voltage <= cal.max_voltage_v
            or not 0 < state.temperature < 55
            or state.offset != cal.offset_raw
            or not state.low <= cal.closed_count < cal.open_count <= state.high
            or not cal.closed_count <= state.position <= cal.open_count
        ):
            raise RuntimeError("从夹爪标定、力矩、供电或反馈异常")
        if state.load >= state.torque:
            raise self._tracking_error(
                f"左夹爪负载达到限矩（上限原值 {state.torque}）", state
            )
        if self._goal is not None and self._goal != state.goal:
            raise RuntimeError("从夹爪位置指令未生效或被其他程序改写")
        width = cal.width(state.position)
        outside = not 5 <= width <= cal.open_mm - 5
        if (
            initial_target is not None
            and not state.enabled
            and (outside or abs(state.position - initial_target) > 10)
        ):
            raise RuntimeError(
                f"左爪当前开度 {width:.1f} mm，"
                f"目标约 {cal.width(initial_target):.1f} mm。"
                "请确认夹爪卸力、空载，对齐开度后重试"
            )
        if outside or not 5 <= cal.width(state.goal) <= cal.open_mm - 5:
            raise RuntimeError("左夹爪位置或目标超出跟随范围")
        self._goal = state.goal

    def _check_unloaded(self, state: ServoState, target: int) -> None:
        if state.enabled:
            raise RuntimeError("左夹爪已使能，无法确认控制归属")
        if self._anchor is None:
            self._anchor = state.position
        if (
            state.moving
            or state.speed
            or state.load
            or abs(state.current) > 4
            or not 11.7 <= state.voltage <= 13
            or not 15 <= state.temperature <= 41
            or abs(self._anchor - state.position) > 1
            or state.feedback_goal != state.position
        ):
            raise RuntimeError("左夹爪接管失败，请检查空载、静止、供电和原位目标")
        self._aligned_target = target

    def _follow(
        self,
        target: int,
        state: ServoState,
        aligned: bool,
        ready: Callable[[], None],
    ) -> int | None:
        if aligned:
            if (
                state.moving
                or state.speed
                or abs(state.position - target) > 10
                or abs(state.position - state.goal) > _DELTA
            ):
                raise RuntimeError("主从夹爪未静止对位")
            self._aligned_target = target
            return None
        if self._config.fast_follow:
            # 只跟当前目标。左爪滞后时不累积位置，反向时允许立即替换旧目标。
            goal = max(
                state.position - _MAX_LEAD, min(target, state.position + _MAX_LEAD)
            )
            if abs(goal - state.goal) < _DELTA:
                return None
        else:
            goal = self._slow_goal(target, state)
            if goal is None:
                return None
        if self._aligned_target is not None:
            # 不把初始对位的容差转换成运动，需主端主动越过初始误差区。
            lo, hi = sorted((state.goal, self._aligned_target))
            if lo - _DELTA < target < hi + _DELTA:
                return None
        self.follower.move(goal, ready, tracking=self._config.fast_follow)
        if self._config.fast_follow and abs(goal - state.position) > _DELTA:
            if self._progress is None:
                self._progress = (time.monotonic(), state.position)
            elif (goal - state.position) * (state.goal - state.position) < 0:
                # 改用换向点计算实际进展，但不能靠反复换向重置超时。
                self._progress = (self._progress[0], state.position)
        self._aligned_target = None
        self._goal = goal
        return goal

    def _check_progress(self, state: ServoState) -> None:
        error = state.goal - state.position
        if abs(error) > _MAX_LEAD + _MAX_LAG:
            raise self._tracking_error("左夹爪跟踪偏差过大", state)
        if abs(error) <= _DELTA:
            self._progress = None
            return
        # 持续移动时目标也在更新，不能用目标误差是否减小判断受阻。
        # 计时只由实测推进重置，避免小幅抖动或改写目标延长等待。
        now = time.monotonic()
        direction = 1 if error > 0 else -1
        if (
            self._progress is None
            or (state.position - self._progress[1]) * direction >= _DELTA
        ):
            self._progress = (now, state.position)
        elif now - self._progress[0] >= _CATCH_UP_S:
            raise self._tracking_error("左夹爪未跟上，请检查是否受阻", state)

    def _slow_goal(self, target: int, state: ServoState) -> int | None:
        lag = abs(state.position - state.goal)
        if lag > _MAX_LAG:
            raise self._tracking_error("左夹爪跟踪偏差过大", state)
        change = target - state.goal
        # 旧目标尚未到达。继续同向走一步会超出 6 个计数，暂停写入。
        # 反向操作可以缩小偏差。主端回到死区不代表舵机已经追上。
        reducing_error = (
            abs(change) >= _DELTA and change * (state.position - state.goal) > 0
        )
        if lag > _DELTA and not reducing_error:
            now = time.monotonic()
            if self._lag_since is None:
                self._lag_since = now
            elif now - self._lag_since >= _CATCH_UP_S:
                raise self._tracking_error("左夹爪未跟上，请检查是否受阻", state)
            return None
        self._lag_since = None
        if abs(change) < _DELTA:
            return None
        goal = state.goal + max(-_DELTA, min(change, _DELTA))
        if abs(goal - state.position) > _MAX_LAG:
            raise self._tracking_error("左夹爪目标超出跟踪范围", state)

        return goal

    @staticmethod
    def _tracking_error(reason: str, state: ServoState) -> RuntimeError:
        return RuntimeError(
            f"{reason}（实测 {state.position}，目标 {state.goal}，"
            f"偏差 {abs(state.position - state.goal)} 个计数，"
            f"速度原值 {state.speed}，负载原值 {state.load}）"
        )
