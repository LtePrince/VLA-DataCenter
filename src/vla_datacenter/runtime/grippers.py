"""主从夹爪的同步采样、对位和限速跟随，在双臂运动线程中运行。"""

import logging
import time
from collections import deque
from collections.abc import Callable
from contextlib import ExitStack, contextmanager

from vla_datacenter.configs.gripper import (
    REST_TOLERANCE_DEG,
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
from vla_datacenter.runtime.grip_diagnostics import GripDiagnostics

_CONTROL_PERIOD = 0.035  # 50 Hz 运动线程通常每两轮才允许更新目标
_SAMPLE_BUDGET = 0.035
_STALE = 0.1
_MAX_PREFLIGHT_GAP = 0.15  # 与双臂循环时限一致，超出时不能继续等待。
_log = logging.getLogger(__name__)
_DRIFT_WINDOW = 0.2  # 卸力后只看短时间内的位置变化，允许被动缓慢回弹。
_SETTLE = 5.0  # 双臂柔顺过渡期间只观察对位
_DELTA = 3  # 静止容差、目标死区和普通模式的步长
_FEEDBACK_TOLERANCE = 3  # 仅用于使能后的实测读数，不能作为指令余量。
_MAX_LAG = 2 * _DELTA
_MAX_LEAD = 32  # 快速跟随始终基于本轮实测位置，2080 约 7.2 mm
_OPEN_LEAD = 8  # 自主张开用低速，每轮目标领先实测不超过约 1.8 mm
_OPEN_TIMEOUT = 12.0
_JUMP_DEG = 10.0
_CATCH_UP_S = 0.1  # 暂停推进左爪目标，等待下一轮实测。不能阻塞双臂线程。


@contextmanager
def open_home_release(check: Callable[[], None]):
    """独立回 HOME 只连接托管左爪，直接卸力，保留独占串口至回位完成。"""
    config = load_gripper_config()
    if not config or not config.manage_follower:
        yield
        return
    follower = ST3215Gripper(
        config.port, config.servo_id, check, follow=True, managed=True
    )
    follower.open()
    try:
        follower.release_for_home()
        yield
    finally:
        follower.close()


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
        boost_limit=config.boost_limit,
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
        self._diagnostics = GripDiagnostics()
        self._reset()

    def _reset(self, *, goal: int | None = None) -> None:
        self._temperatures: deque[tuple[float, int, int]] = deque(maxlen=50)
        self._snapshot: dict = {}
        self._control_snapshot: dict = {}
        self._started = None
        self._last = 0.0
        self._last_control = 0.0
        self._last_step = 0.0
        self._restarted = False
        self._goal = goal
        self._aligned_target = None
        self._engaged = False
        self._paused = False
        self._ready = False
        self._anchor: int | None = None
        self._unloaded: deque[tuple[float, int]] = deque()
        self._open_from: int | None = None
        self._lag_since: float | None = None
        self._progress: tuple[float, int] | None = None
        self._jump_from: float | None = None
        self._opening_since: float | None = None
        self._open_frames = 0
        self._closing = False
        self._issued_lead = _MAX_LEAD
        self._phase: str | None = None
        self._torque: int | None = None
        self._deep_contact = False
        self._pressure_confirmed = False
        self._pressure_active = False
        self._retract_from: int | None = None
        self._wait_for_open = False
        self._tighten_next = False
        self._held_contact = False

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
            try:
                devices.close()
            finally:
                self._diagnostics.flush()

    def pause_for_home(self) -> None:
        if not self.ready:
            raise RuntimeError("夹爪未就绪，不能暂停跟随回 HOME")
        try:
            # 回位无需重新接管或对齐。沿用影子连接，仅卸力并确认结果。
            if self._engaged:
                self.follower.release()
            # 保留排他连接和上次目标，恢复时仍能识别回位期间的外部改写。
            self._diagnostics.end_grip()
            self._reset(goal=self._goal)
            self._paused = True
        except BaseException:
            self.close()
            raise

    def resume_after_home(self) -> None:
        if not self._paused:
            raise RuntimeError("夹爪未暂停，不能恢复跟随")
        # 第一轮影子跟随才重新采样。回位过程中不读夹爪状态。
        self._paused = False

    def check_before_send(self) -> None:
        """影子周期已延迟时，在首轴发送前补读。正常周期不增加串口请求。"""
        if not (self._engaged and self._config.fast_follow):
            return
        if 0 <= time.monotonic() - self._last < _CONTROL_PERIOD:
            return
        # 只允许撤销加力及撤回越界压力目标，禁止推进、回弹或升限。
        self._step(monitor=True)

    def step(self) -> dict:
        return self._step(monitor=False)

    def _step(self, *, monitor: bool) -> dict:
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
            control = not monitor
            if self._started is None:
                self._check_config()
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
                    self._unloaded.clear()
                    _log.warning("夹爪尚未使能，重新检查静止对位，%s", timing)
                if now - self._last_control < _CONTROL_PERIOD:
                    if not (self._engaged and self._config.fast_follow):
                        return dict(self._snapshot)
                    # 每轮检查两端。中间轮次只允许撤销加力，不推进目标。
                    control = False
            aligned = now - self._started < _SETTLE
            self._sample(aligned=aligned, control=control)
            self._ready = not aligned and self._opening_since is None
            return dict(self._snapshot)
        except BaseException as exc:
            if self._anchor is not None and self._snapshot:
                exc.add_note(
                    f"夹爪阶段 {self._phase or 'preflight'}，"
                    f"左爪初始 {self._anchor} 格，"
                    f"上次实测 {self._snapshot['follower_count']} 格，"
                    f"最后目标 {self._goal} 格，"
                    f"上次右爪 {self._snapshot['master_deg']:.3f}°"
                )
                exc.add_note(
                    f"上次温度 {self._snapshot['follower_temperature_c']}°C，"
                    f"上次负载 {self._snapshot['follower_load']}，"
                    f"上次限矩 {self._snapshot['follower_torque_limit']}"
                )
            self.close()
            raise

    def _sample(self, *, aligned: bool, control: bool = True):
        start = time.monotonic()
        if self._engaged and not 0 <= start - self._last <= _STALE:
            raise RuntimeError(
                f"夹爪控制周期超时（采样间隔 {(start - self._last) * 1000:.1f} ms）"
            )
        state = self.follower.read()
        sampled_at = time.time()
        feedback = self.master.read()
        if not 0 <= time.monotonic() - start < _SAMPLE_BUDGET:
            raise RuntimeError("主从夹爪采样超时")
        stamp, angle = feedback.timestamp, feedback.angle_deg
        force, status = feedback.force_n, feedback.status
        cal = self._config.calibration
        command = None
        if self._config.mode == "follow":
            if not self._snapshot and self._config.manage_follower:
                _log.info(
                    "夹爪初始读数，左爪实测 %d 格，目标 %d 格，反馈目标 %d 格，"
                    "使能 %s，负载 %d，右爪 %.3f°",
                    state.position,
                    state.goal,
                    state.feedback_goal,
                    state.enabled,
                    state.load,
                    angle,
                )
            expected_status = 0xC0 if cal.master_homed else 0x40
            if status != expected_status:
                raise RuntimeError(f"右夹爪使能或归零状态与标定不符（0x{status:02X}）")
            if abs(force) > 1:
                raise RuntimeError(f"右夹爪受力异常（{force:.3f} N）")
            fast = self._config.fast_follow and self._engaged and not aligned
            fresh = self._is_new_frame(feedback, aligned=aligned, fast=fast)

            def ready():
                if (
                    not 0 <= time.monotonic() - start < _SAMPLE_BUDGET
                    or not 0 <= time.time() - stamp <= _STALE
                ):
                    raise RuntimeError("夹爪读数过期")

            target = self._config.follow_target(angle)
            spring = self._config.master_spring
            if (
                spring
                and (aligned or not self.ready)
                and abs(spring.rest_deg - angle) > REST_TOLERANCE_DEG
            ):
                raise RuntimeError("请松开右夹爪，将开度恢复至示教休止位")
            takeover = self._config.manage_follower and not self._engaged
            match_width = takeover and not self._config.open_on_start
            self._validate_follower(cal, state, target if match_width else None)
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
                    self._phase = "following"
                    if self._config.open_on_start:
                        self._phase = "opening"
                        self._opening_since = time.monotonic()
                        self._open_from = before.position
                        self._aligned_target = None
            else:
                if not state.enabled:
                    raise RuntimeError("左夹爪未使能，已停止跟随")
                if self._opening_since is not None:
                    self._check_progress(state)
                    command = self._open_follower(
                        state, target, fresh, ready, control=control
                    )
                elif fast:
                    new_control = control and fresh
                    confirmed = new_control and self._confirmed_angle(angle)
                    squeeze = self._config.squeeze
                    deep = squeeze is not None and angle <= squeeze.full_grip_deg
                    contact = self._in_contact(state, deep=deep)
                    changed = self._adjust_limit(
                        state,
                        feedback,
                        ready,
                        contact=contact,
                        new_control=new_control,
                        confirmed=confirmed,
                    )
                    if self._pressure_active and (
                        not state.load
                        or state.load_reverse
                        or angle > self._config.squeeze.full_grip_deg
                        or not 0 <= time.time() - stamp < _SAMPLE_BUDGET
                    ):
                        # 降限不会清除舵机的旧目标。即使在补读帧也要取消向内施压。
                        self._check_progress(state, contact=True)
                        self._phase = "following"
                        self._held_contact = False
                        self._wait_for_open = True
                        low, _ = self._config.command_limits
                        command = self._move(
                            max(low, state.position), state, ready, tracking=False
                        )
                    elif self._wait_for_open and not (
                        confirmed
                        and 0 <= time.time() - stamp < _SAMPLE_BUDGET
                        and angle > self._config.squeeze.full_grip_deg
                        and target >= state.position
                    ):
                        # 失载后右手可能还在捏紧。等开度重新对上，禁止自动快闭。
                        self._check_progress(state)
                    elif not control:
                        self._check_progress(state, contact=contact)
                    else:
                        self._wait_for_open = False
                        command = self._track_follower(
                            state,
                            target,
                            confirmed,
                            ready,
                            feedback=feedback,
                            contact=contact,
                            limit_changed=changed,
                        )
                    if deep:
                        self._diagnostics.sample(
                            start,
                            feedback,
                            state,
                            self._torque,
                            self._goal,
                            tightening=command is not None
                            and self._phase == "tightening",
                            age=time.time() - stamp,
                            contact=contact,
                        )
                    else:
                        self._diagnostics.end_grip()
                elif fresh:
                    command = self._follow(target, state, aligned, ready)
            if (
                control
                and fresh
                and spring
                and not aligned
                and (not self._config.manage_follower or self._engaged)
            ):
                # 只在左端已经确认接管后回弹。
                self.master.spring(spring.command_deg, spring.force_n, ready)
        self._last = start
        self._temperatures.append((start, state.temperature, state.torque))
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
                max(0.0, cal.width(state.position))
                if cal
                and cal.offset_raw == state.offset
                and (
                    cal.closed_count <= state.position <= cal.open_count
                    or self._pressure_active
                    or self._retract_from is not None
                )
                else None
            ),
            "follower_enabled": state.enabled,
            "follower_torque_limit": self._torque
            if self._torque is not None
            else state.torque,
            "follower_load": state.load,
            "follower_load_reverse": state.load_reverse,
            "follower_current_raw": state.current,
            "follower_phase": self._phase,
            "follower_voltage_v": state.voltage,
            "follower_temperature_c": state.temperature,
            "command_count": command,
        }
        if control:
            self._last_control = start
            self._control_snapshot = self._snapshot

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
                # 中间只读轮次不能消耗一帧。已参与过控制的帧不能重复使用。
                return sample.timestamp > self._control_snapshot["master_timestamp"]
            raise RuntimeError("主夹爪反馈时间戳未更新")
        if not fast and abs(sample.angle_deg - last["master_deg"]) > _JUMP_DEG:
            raise RuntimeError(
                f"主夹爪角度跳变（{last['master_deg']:.2f}° → "
                f"{sample.angle_deg:.2f}°，间隔 {dt * 1000:.1f} ms）"
            )
        return True

    def _confirmed_angle(self, angle: float) -> bool:
        """快速开合可跨越 10°。大变化需两帧落在原角度同侧，孤立尖峰不驱动。"""
        previous = self._control_snapshot["master_deg"]
        origin = previous if self._jump_from is None else self._jump_from
        if abs(angle - origin) <= _JUMP_DEG or (
            self._jump_from is not None
            and (previous - origin) * (angle - origin) > 0
            and (self._snapshot["master_deg"] - origin) * (angle - origin) > 0
        ):
            self._jump_from = None
            return True
        self._jump_from = origin
        return False

    def _validate_follower(
        self, cal: Calibration, state: ServoState, initial_target: int | None = None
    ) -> None:
        issues = []
        base = cal.max_torque_pct * 10
        boost = self._config.boost_limit
        if boost and not boost <= state.max_torque <= 1000:
            issues.append(f"舵机最大限矩原值 {state.max_torque}（需要 {boost}～1000）")
        if boost and self._torque is None and state.torque != base:
            issues.append(f"启动限矩原值 {state.torque}（应为 {base}）")
        elif self._torque is not None and state.torque != self._torque:
            issues.append(f"限矩发生变化（应为 {self._torque}，实测 {state.torque}）")
        elif not 0 < state.torque <= (boost or base):
            issues.append(f"限矩原值 {state.torque}（允许 1～{base}）")
        if not cal.min_voltage_v <= state.voltage <= cal.max_voltage_v:
            issues.append(
                f"电压 {state.voltage:.1f} V"
                f"（允许 {cal.min_voltage_v}～{cal.max_voltage_v} V）"
            )
        if not 0 < state.temperature < 55:
            issues.append(f"温度 {state.temperature}°C（须高于 0°C 且低于 55°C）")
        if state.offset != cal.offset_raw:
            issues.append(f"零点偏移 {state.offset}（标定值 {cal.offset_raw}）")
        if not state.low <= cal.closed_count < cal.open_count <= state.high:
            issues.append(
                f"舵机限位 {state.low}～{state.high} 格"
                f"（须覆盖标定范围 {cal.closed_count}～{cal.open_count} 格）"
            )
        low, high = self._config.command_limits
        tolerance = _FEEDBACK_TOLERANCE if state.enabled else 0
        if state.position >= low - tolerance:
            self._retract_from = None
        squeeze = self._config.squeeze
        # 只有本次已确认下发的压力目标及其退回过程允许越过标定零开度。
        physical_low = cal.closed_count
        if (
            squeeze
            and squeeze.pressure_min_count is not None
            and self._engaged
            and state.enabled
            and state.goal == self._goal
            and (self._pressure_active or self._retract_from is not None)
        ):
            anchor = state.goal if self._pressure_active else self._retract_from
            physical_low = max(
                squeeze.pressure_min_count, state.low, anchor - tolerance
            )
        if not physical_low <= state.position <= cal.open_count:
            issues.append(
                f"实测位置 {state.position} 格"
                f"（允许范围 {physical_low}～{cal.open_count} 格）"
            )
        if issues:
            error = RuntimeError("左夹爪" + "，".join(issues))
            error.add_note(f"左夹爪故障帧 {state}")
            if self._temperatures:
                now = time.monotonic()
                readings = " ".join(
                    f"{(t - now) * 1000:.0f}/{temp}/{limit}"
                    for t, temp, limit in self._temperatures
                )
                error.add_note(f"前序采样（相对毫秒/温度°C/限矩原值） {readings}")
            raise error
        self._torque = state.torque
        # 手动跟随时，负载可以抵达现有限矩。自动张开、接管时不允许饱和。
        manual = self._config.grip_on_contact and self.ready and self._engaged
        if state.load > state.torque or (state.load == state.torque and not manual):
            raise self._tracking_error(
                f"左夹爪负载达到限矩（上限原值 {state.torque}）", state
            )
        if self._goal is not None and self._goal != state.goal:
            raise RuntimeError("从夹爪位置指令未生效或被其他程序改写")
        actual_low = (
            physical_low
            if self._pressure_active or self._retract_from is not None
            else low - tolerance
        )
        outside = not actual_low <= state.position <= high + tolerance
        if (
            initial_target is not None
            and not state.enabled
            and (outside or abs(state.position - initial_target) > 10)
        ):
            raise RuntimeError(
                f"左爪当前开度 {cal.width(state.position):.1f} mm，"
                f"目标约 {cal.width(initial_target):.1f} mm。"
                "请确认夹爪卸力、空载，对齐开度后重试"
            )
        if outside:
            raise self._tracking_error(
                f"左夹爪实测位置超出范围 {actual_low}～{high + tolerance}", state
            )
        if squeeze and squeeze.pressure_min_count is not None:
            # 卸力不清除位置寄存器。仅在卸力且空载原位验证通过后，接管
            # 流程才会以实测位置覆盖残留目标，绝不重发该压力目标。
            pending = (
                not self._engaged
                and not state.enabled
                and state.feedback_goal == state.position
                and 0 < state.position - state.goal <= self._config.contact_lead_counts
            )
            if pending or (self._pressure_active and self._goal == state.goal):
                low = max(squeeze.pressure_min_count, state.low)
        if not low <= state.goal <= high:
            raise self._tracking_error(f"左夹爪目标超出范围 {low}～{high}", state)
        self._goal = state.goal

    def _check_unloaded(self, state: ServoState, target: int) -> None:
        if state.enabled:
            raise RuntimeError("左夹爪已使能，无法确认控制归属")
        if self._anchor is None:
            self._anchor = state.position
        issues = []
        if state.moving or state.speed:
            issues.append(
                f"未静止（运动位 {int(state.moving)}，速度原值 {state.speed}）"
            )
        if state.load or abs(state.current) > 4:
            issues.append(f"未确认空载（负载 {state.load}，电流原值 {state.current}）")
        if not 11.7 <= state.voltage <= 13:
            issues.append(f"电压 {state.voltage:.1f} V（接管要求 11.7～13 V）")
        if not 15 <= state.temperature <= 41:
            issues.append(f"温度 {state.temperature}°C（接管要求 15～41°C）")
        if state.feedback_goal != state.position:
            issues.append(
                f"原位目标 {state.feedback_goal} 与实测 {state.position} 不符"
            )
        if self._config.open_on_start:
            now = time.monotonic()
            self._unloaded.append((now, state.position))
            while self._unloaded[0][0] < now - _DRIFT_WINDOW:
                self._unloaded.popleft()
            counts = [position for _, position in self._unloaded]
            drift = max(counts) - min(counts)
            if drift > _DELTA:
                issues.append(f"未静止（近 200 ms 变化 {drift} 格，允许 {_DELTA} 格）")
        elif abs(self._anchor - state.position) > 1:
            issues.append(f"未静止（初始 {self._anchor} 格，实测 {state.position} 格）")
        if issues:
            error = RuntimeError("左夹爪接管失败，" + "，".join(issues))
            error.add_note(f"左夹爪接管故障帧 {state}")
            raise error
        self._aligned_target = target

    def _open_follower(
        self,
        state: ServoState,
        target: int,
        fresh: bool,
        ready: Callable[[], None],
        *,
        control: bool,
    ) -> int | None:
        """原位接管后低速张开。每次只处理一帧，双臂控制和停机检查继续运行。"""
        if time.monotonic() - self._opening_since >= _OPEN_TIMEOUT:
            raise self._tracking_error("左夹爪启动张开超时", state)
        if (
            self._open_from is None
            or state.goal > target
            or state.position + _DELTA < self._open_from
        ):
            raise self._tracking_error("左夹爪启动张开方向或目标异常", state)
        at_target = (
            state.goal == target
            and abs(target - state.position) <= _DELTA
            and abs(target - state.feedback_goal) <= _DELTA
            and not state.speed
            and not state.moving
        )
        if not at_target or (control and not fresh):
            self._open_frames = 0
        if not control or not fresh:
            return None
        if at_target:
            self._open_frames += 1
            if self._open_frames >= 2:
                self._opening_since = None
                self._phase = "following"
            return None
        goal = min(target, state.position + _OPEN_LEAD)
        if goal <= state.goal or (goal != target and goal - state.goal < _DELTA):
            return None
        return self._move(goal, state, ready, tracking=False)

    def _in_contact(self, state: ServoState, *, deep: bool) -> bool:
        if not (
            self._config.grip_on_contact
            and self._closing
            and state.goal <= state.position
            and state.load > 0
            and not state.load_reverse
        ):
            return False
        previous = self._control_snapshot["follower_count"]
        if deep:
            # 深捏允许边闭合边施压，速度和位置只用于排除反向张开。
            return (
                state.speed <= 0
                and state.position <= previous + 1
                and state.position <= self._snapshot["follower_count"] + 1
            )
        # 普通跟随保留原有接触检测，避免将快速跟随时的运动负载当成夹持。
        return (
            not state.speed and not state.moving and abs(state.position - previous) <= 1
        )

    def _adjust_limit(
        self,
        state: ServoState,
        feedback: MasterSample,
        ready: Callable[[], None],
        *,
        contact: bool,
        new_control: bool,
        confirmed: bool,
    ) -> bool:
        """升限要求两次新控制帧确认，撤销加力不等角度跳变确认。"""
        self._pressure_confirmed = False
        if not self._config.squeeze:
            return False
        maximum = self._config.boost_limit
        base = self._config.calibration.max_torque_pct * 10
        loaded = (
            self.ready
            and contact
            and feedback.angle_deg <= self._config.squeeze.full_grip_deg
            and 0 <= time.time() - feedback.timestamp < _SAMPLE_BUDGET
        )
        if not loaded:
            self._deep_contact = False
        elif new_control:
            self._pressure_confirmed = self._deep_contact and confirmed
            self._deep_contact = True
        if maximum is None:
            return False
        if not loaded:
            self._tighten_next = False
            if state.torque == base:
                return False
            limit = base
        else:
            if (
                not self._pressure_confirmed
                or state.goal >= state.position
                or state.torque >= maximum
            ):
                return False
            # 上一档已有余量时，先用一轮带载反馈收紧位置。连续改限矩会
            # 占满控制帧，物体稍有压缩又降档时，位置目标可能一直不变。
            if self._tighten_next and state.load < state.torque:
                self._tighten_next = False
                return False
            self._check_progress(state, contact=True)
            limit = min(state.torque + 50, maximum)
        self.follower.set_torque_limit(state, limit, ready)
        self._torque = limit
        self._tighten_next = limit > base
        self._phase = "tightening" if limit > base else "following"
        return True

    def _track_follower(
        self,
        state: ServoState,
        target: int,
        confirmed: bool,
        ready: Callable[[], None],
        *,
        feedback: MasterSample,
        contact: bool,
        limit_changed: bool,
    ) -> int | None:
        """右手决定目标。负载只能辅助判断接触，不能证明已经抓稳。"""
        if not limit_changed:
            self._phase = "following"
        gripping = self._config.grip_on_contact and self._closing
        normal_min, normal_max = self._config.calibration.follow_limits
        squeeze = self._config.squeeze
        deep = squeeze is not None and target == squeeze.min_count
        # 较厚的物体上，右手退出深捏区时，映射开度可能仍比舵机目标小。
        # 先把扩大的目标差收回普通范围，避免继续维持额外夹紧量。
        if (
            confirmed
            and gripping
            and self._issued_lead > _MAX_LEAD
            and self._config.squeeze is not None
            and target > self._config.squeeze.min_count
            and state.position - state.goal > _MAX_LEAD
        ):
            target = max(target, state.position - _MAX_LEAD)
        releasing = (
            gripping
            and confirmed
            and not deep
            and target > state.goal
            and (
                target - state.goal >= _DELTA
                or target <= normal_min
                or target == normal_max
            )
        )
        if releasing or (
            not self._pressure_active
            and not state.load
            and not state.moving
            and not state.speed
            and abs(state.position - state.goal) <= _DELTA
        ):
            self._held_contact = False
        elif contact:
            self._held_contact = True
        # 快闭转夹持时，左爪可能沿闭合方向越过旧目标。必须同时看到
        # 持续深捏、同向负载、负速度和实际位移，才能沿闭合方向判断进展。
        previous = self._control_snapshot
        latest = self._snapshot
        closing_past_goal = (
            gripping
            and self._held_contact
            and deep
            and confirmed
            and target < state.position < state.goal
            and 0 <= time.time() - feedback.timestamp < _SAMPLE_BUDGET
            and state.speed < 0
            and state.position < latest["follower_count"]
            and state.position <= previous["follower_count"] - _DELTA
            and 0 < state.load < state.torque
            and not state.load_reverse
            and all(
                frame["master_deg"] <= squeeze.full_grip_deg
                and frame["follower_load"] > 0
                and not frame["follower_load_reverse"]
                for frame in (previous, latest)
            )
        )
        # 仅人工闭合且有同向负载时可维持夹持。反向指令不因上一帧受阻而丢失。
        self._check_progress(
            state, contact=contact or releasing, closing_past_goal=closing_past_goal
        )
        if self._retract_from is not None:
            return None
        # 升限帧不叠加闭合位移。降限后仍优先响应松手，保留所有跟踪检查。
        if limit_changed and not releasing:
            return None
        if contact and not releasing:
            self._phase = "holding"
            if not confirmed or state.load == state.torque:
                return None
            # 逐步缩小开度，受右手目标、行程及最大领先距离共同限制。
            lead = _MAX_LEAD
            if deep:
                lead = max(lead, self._config.contact_lead_counts)
                if self._pressure_confirmed and squeeze.pressure_min_count is not None:
                    target = max(squeeze.pressure_min_count, state.low)
            goal = max(target, state.position - lead, state.goal - _DELTA)
            if goal >= state.goal:
                return None
            self._phase = "tightening"
            return self._move(goal, state, ready, tracking=False)
        if not confirmed or self._pressure_active:
            return None
        if closing_past_goal:
            # 只从实测位置慢收一步，不进入越标定施压区。
            self._phase = "tightening"
            goal = max(target, state.position - _DELTA)
            return self._move(goal, state, ready, tracking=False)
        if (
            not releasing
            and target < state.goal
            and (self._held_contact or state.load >= state.torque)
        ):
            # 接触后的微动不应退回快速追赶。等待重新确认受力或右手松开。
            return None
        if (
            gripping
            and not releasing
            and (state.load == state.torque or state.position - state.goal > _MAX_LEAD)
        ):
            return None
        if target < normal_min:
            # 快速接近只到常规闭合点，不能一帧跨入深捏区。
            if state.goal > normal_min:
                target = normal_min
            else:
                if target == state.goal:
                    return None
                if target < state.goal and (
                    state.load >= state.torque
                    or state.position - state.goal > _DELTA
                    or state.speed
                ):
                    return None
                goal = max(state.goal - _DELTA, min(target, state.goal + _DELTA))
                if goal < state.goal:
                    self._phase = "tightening"
                else:
                    goal = max(goal, state.position - _MAX_LEAD)
                return self._move(goal, state, ready, tracking=False)
        return self._follow(target, state, False, ready)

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
            endpoint = goal in self._config.calibration.follow_limits
            if goal == state.goal or (not endpoint and abs(goal - state.goal) < _DELTA):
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
        return self._move(goal, state, ready, tracking=self._config.fast_follow)

    def _move(
        self, goal: int, state: ServoState, ready: Callable[[], None], *, tracking: bool
    ) -> int:
        low, high = self._config.command_limits
        pressure = goal < low
        squeeze = self._config.squeeze
        if (
            pressure
            and squeeze
            and squeeze.pressure_min_count is not None
            and self._pressure_confirmed
            and self._engaged
            and self.ready
            and self._phase == "tightening"
            and not tracking
            and self._in_contact(state, deep=True)
            and state.load < state.torque
            and 0 < state.goal - goal <= _DELTA
        ):
            low = max(squeeze.pressure_min_count, state.low)
        if not low <= goal <= high:
            raise self._tracking_error(
                f"左夹爪待发目标 {goal} 超出范围 {low}～{high}", state
            )
        lead_limit = _MAX_LEAD
        if self._phase == "tightening" and not tracking:
            lead_limit = max(lead_limit, self._config.contact_lead_counts)
        if state.position - goal > lead_limit:
            raise self._tracking_error("左夹爪待发目标超出夹持距离", state)
        self.follower.move(goal, ready, tracking=tracking)
        if self._pressure_active and not pressure:
            self._retract_from = state.position
        self._pressure_active = pressure
        self._closing = goal < state.position
        # 已发出的深捏目标可以大于普通跟随的领先量，松手时仍须能换向。
        self._issued_lead = max(_MAX_LEAD, state.position - goal)
        if self._config.fast_follow and abs(goal - state.position) > _DELTA:
            if self._progress is None:
                self._progress = (time.monotonic(), state.position)
            elif (goal - state.position) * (state.goal - state.position) < 0:
                # 改用换向点计算实际进展，但不能靠反复换向重置超时。
                self._progress = (self._progress[0], state.position)
        self._aligned_target = None
        self._goal = goal
        return goal

    def _check_progress(
        self,
        state: ServoState,
        *,
        contact: bool = False,
        closing_past_goal: bool = False,
    ) -> None:
        error = state.goal - state.position
        lead = _MAX_LEAD if error > 0 else self._issued_lead
        if self._retract_from is not None:
            lead = max(lead, state.goal - self._retract_from)
        if self._opening_since is not None:
            lead = _OPEN_LEAD
        if abs(error) > lead + _MAX_LAG:
            raise self._tracking_error("左夹爪跟踪偏差过大", state)
        if abs(error) <= _DELTA or contact:
            self._progress = None
            return
        # 持续移动时目标也在更新，不能用目标误差是否减小判断受阻。
        # 计时只由实测推进重置，避免小幅抖动或改写目标延长等待。
        now = time.monotonic()
        direction = 1 if error > 0 and not closing_past_goal else -1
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
