"""独立回位只连接左爪。双臂到 HOME 后，随持位周期逐步张开。"""

import time
from collections.abc import Callable, Iterator
from contextlib import contextmanager

from vla_datacenter.configs.gripper import GripperConfig, load_gripper_config
from vla_datacenter.drivers.gripper import FollowerGripper, ServoState, ST3215Gripper

CONTROL_PERIOD = 0.035
OPEN_LEAD = 8
OPEN_TIMEOUT = 12.0
_DELTA = 3
_STILL_WINDOW = 0.2
_STALE = 0.1


def follower_issues(
    state: ServoState, config: GripperConfig, expected_torque: int | None
) -> list[str]:
    """跟随和回位共用的左爪配置、供电、温度和限矩检查。"""
    issues = []
    cal = config.calibration
    base = cal.max_torque_pct * 10
    boost = config.boost_limit
    if boost and not boost <= state.max_torque <= 1000:
        issues.append(f"舵机最大限矩原值 {state.max_torque}（需要 {boost}～1000）")
    if boost and expected_torque is None and state.torque != base:
        issues.append(f"启动限矩原值 {state.torque}（应为 {base}）")
    elif expected_torque is not None and state.torque != expected_torque:
        issues.append(f"限矩发生变化（应为 {expected_torque}，实测 {state.torque}）")
    elif not 0 < state.torque <= (boost or base):
        issues.append(f"限矩原值 {state.torque}（允许 1～{boost or base}）")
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
    return issues


def unloaded_issues(state: ServoState) -> list[str]:
    """核对卸力后能否安全地将实测位置写为原位目标。"""
    issues = []
    if state.moving or state.speed:
        issues.append(f"未静止（运动位 {int(state.moving)}，速度原值 {state.speed}）")
    if state.load or abs(state.current) > 4:
        issues.append(f"未确认空载（负载 {state.load}，电流原值 {state.current}）")
    if not 11.7 <= state.voltage <= 13:
        issues.append(f"电压 {state.voltage:.1f} V（接管要求 11.7～13 V）")
    if not 15 <= state.temperature <= 41:
        issues.append(f"温度 {state.temperature}°C（接管要求 15～41°C）")
    if state.feedback_goal != state.position:
        issues.append(f"原位目标 {state.feedback_goal} 与实测 {state.position} 不符")
    return issues


def is_residual_pressure_goal(state: ServoState, config: GripperConfig) -> bool:
    """识别卸力后 RAM 42 的旧压力目标。接管前仍须独立检查静止和空载。"""
    squeeze = config.squeeze
    if not squeeze or squeeze.pressure_min_count is None:
        return False
    low, high = config.command_limits
    # 卸力后左爪可以被动张开。夹持时的领先距离只约束在用指令，
    # 接管首写使用当前实测位置，绝不重新执行这个旧目标。
    return (
        not state.enabled
        and state.feedback_goal == state.position
        and low <= state.position <= high
        and max(squeeze.pressure_min_count, state.low) <= state.goal < low
    )


def at_open_target(state: ServoState, target: int) -> bool:
    return (
        state.goal == target
        and abs(target - state.position) <= _DELTA
        and abs(target - state.feedback_goal) <= _DELTA
        and not state.speed
        and not state.moving
    )


def next_open_goal(state: ServoState, target: int) -> int | None:
    """只从实测位置向外推进，不能叠加尚未到达的步长。"""
    goal = min(target, state.position + OPEN_LEAD)
    if goal <= state.goal or (goal != target and goal - state.goal < _DELTA):
        return None
    return goal


@contextmanager
def open_home_release(
    check: Callable[[], None],
) -> Iterator["HomeGripper | None"]:
    """先直接卸力，独占串口直到双臂回位和左爪张开完成。"""
    config = load_gripper_config()
    if not config or not config.manage_follower:
        yield None
        return
    follower = ST3215Gripper(
        config.port,
        config.servo_id,
        check,
        follow=True,
        managed=True,
        position_enables_torque=config.position_enables_torque,
    )
    follower.open()
    try:
        follower.release_for_home()
        yield HomeGripper(follower, config) if config.open_on_start else None
    finally:
        follower.close()


class HomeGripper:
    """只负责已到 HOME 的左爪。调用方持有连接并按双臂周期调用 step。"""

    def __init__(
        self,
        follower: FollowerGripper,
        config: GripperConfig,
        previous_goal: int | None = None,
    ):
        if not config.manage_follower:
            raise ValueError("回 HOME 后张开需要托管左夹爪")
        self.config = config
        self._follower = follower
        self._goal = previous_goal
        self._torque: int | None = None
        self._start: float | None = None
        self._last: float | None = None
        self._control = 0.0
        self._low, self._high = config.command_limits
        self._min_seen = self._high
        self._max_seen = self._low
        self._progress: tuple[float, int] | None = None
        self._engaged = self._finished = self._failed = False
        self._frames = 0

    def _validate(self, state: ServoState) -> None:
        issues = follower_issues(state, self.config, self._torque)
        low, high = self._low, self._high
        if self._engaged:
            if not state.enabled:
                issues.append("左夹爪未使能")
            if state.load >= state.torque:
                issues.append(f"负载 {state.load} 达到限矩 {state.torque}")
        else:
            if state.enabled:
                issues.append("左夹爪已使能，无法确认控制归属")
            issues.extend(unloaded_issues(state))
            self._min_seen = min(self._min_seen, state.position)
            self._max_seen = max(self._max_seen, state.position)
            if self._max_seen - self._min_seen > _DELTA:
                issues.append("左夹爪未静止，200 ms 内位置变化超过 3 格")
        tolerance = _DELTA if self._engaged else 0
        if not low - tolerance <= state.position <= high + tolerance:
            issues.append(f"实测位置 {state.position} 超出允许范围")
        if self._goal is not None and state.goal != self._goal:
            issues.append(f"目标被改写（应为 {self._goal}，回读 {state.goal}）")
        if not low <= state.goal <= high and (
            self._engaged or not is_residual_pressure_goal(state, self.config)
        ):
            issues.append(f"左夹爪目标 {state.goal} 超出允许范围")
        if issues:
            error = RuntimeError("，".join(issues))
            error.add_note(f"左夹爪故障帧 {state}")
            raise error
        self._goal, self._torque = state.goal, state.torque

    def _release(self) -> None:
        self._engaged = False
        self._follower.release()

    def step(self, check: Callable[[], None]) -> bool:
        if self._failed:
            raise RuntimeError("左夹爪张开已中止，禁止自动重试")
        if self._finished:
            return True
        try:
            return self._advance(check)
        except BaseException as exc:
            self._failed = True
            if self._engaged:
                try:
                    self._release()
                except RuntimeError as cleanup:
                    raise RuntimeError(f"{exc}，卸力异常，{cleanup}") from exc
            if isinstance(exc, RuntimeError):
                raise RuntimeError(f"双臂已到 HOME，左夹爪张开失败，{exc}") from exc
            raise

    def _advance(self, check: Callable[[], None]) -> bool:
        start = time.monotonic()
        if self._start is None:
            self._start = start
        if self._last is not None and not 0 <= start - self._last <= _STALE:
            raise RuntimeError("左夹爪采样间隔超时")
        self._last = start

        def ready():
            check()
            now = time.monotonic()
            if not 0 <= now - start < CONTROL_PERIOD:
                raise RuntimeError("左夹爪读数过期")
            if now - self._start >= OPEN_TIMEOUT:
                raise RuntimeError("张开超时")

        ready()
        state = self._follower.read()
        ready()
        self._validate(state)
        if not self._engaged:
            if start - self._start < _STILL_WINDOW:
                return False
            # 写原位也可能立即使能，丢应答或中途取消都需要卸力。
            self._engaged = True
            self._follower.engage(state, ready)
            ready()
            self._goal = state.position
            held = self._follower.read()
            held.check_hold(state, require_enabled=True)
            self._validate(held)
            ready()
            self._max_seen = state.position
            self._control = time.monotonic()
            return False

        self._check_progress(state, start)
        at_target = at_open_target(state, self._high)
        if not at_target:
            self._frames = 0
        if start - self._control < CONTROL_PERIOD:
            return False
        self._control = start
        if at_target:
            self._frames += 1
            if self._frames == 2:
                self._release()
                check()
                self._finished = True
            return self._finished
        goal = next_open_goal(state, self._high)
        if goal is not None:
            self._follower.move(goal, ready, tracking=False)
            self._goal = goal
            self._control = time.monotonic()
            if self._progress is None:
                self._progress = (self._control, state.position)
            ready()
        return False

    def _check_progress(self, state: ServoState, now: float) -> None:
        self._max_seen = max(self._max_seen, state.position)
        if state.position < self._max_seen - _DELTA:
            raise RuntimeError("左夹爪张开方向异常")
        if abs(state.goal - state.position) > OPEN_LEAD + 2 * _DELTA:
            raise RuntimeError("左夹爪跟踪偏差过大")
        if abs(state.goal - state.position) <= _DELTA:
            self._progress = None
        elif self._progress is None or state.position >= self._progress[1] + _DELTA:
            self._progress = (now, state.position)
        elif now - self._progress[0] >= _STALE:
            raise RuntimeError("左夹爪未跟上，请检查是否受阻")
