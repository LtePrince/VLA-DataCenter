"""基于 ST3215 舵机的夹爪驱动。"""

import logging
import time
from collections.abc import Callable
from dataclasses import dataclass, replace

from vla_datacenter.configs.st3215gripper import CALIBRATION_SPAN, ST3215GripperConfig
from vla_datacenter.types.st3215 import ServoMode

from .base import ServoState
from .st3215servo import ST3215Servo

_log = logging.getLogger(__name__)

MOVE_LOAD_LIMIT_PCT = 10
SPEED_CALIBRATION_LOAD = 200  # PRESENT_LOAD 每格 0.1%，20% 为夹紧计时终点


@dataclass(frozen=True, slots=True)
class SpeedCalibration:
    """一次空爪闭合的实测值和按比例校正的速度上限。"""

    distance_mm: float
    elapsed_s: float
    measured_mm_s: float
    old_speed: int
    new_speed: int
    end_load: int


class ST3215Gripper:
    """管理单个夹爪的舵机连接、配置和状态快照。"""

    _LOAD_LIMIT = MOVE_LOAD_LIMIT_PCT * 10  # 负载反馈每格 0.1%
    _OVERLOAD_FRAMES = 3  # 连续超过阈值的反馈帧数
    _POSITION_TOLERANCE = 3  # 到位容差，单位为编码器格
    _CALIBRATION_STEP = 16  # 每次从实测位置向端点推进的格数
    _CALIBRATION_STILL_FRAMES = 20  # 两个方向确认端点所需的连续相同位置帧数
    _CALIBRATION_TIMEOUT = 30.0  # 每个方向的最长寻端时间，单位为秒
    _SPEED_TIMEOUT = 12.0  # 速度校正单程超时，单位为秒

    def __init__(
        self,
        port: str,
        servo_id: int,
        config: ST3215GripperConfig,
    ) -> None:
        """初始化夹爪驱动。

        port: 串口设备路径。
        servo_id: 舵机通信 ID。
        config: 夹爪的机械标定和运动参数。
        """

        self._servo = ST3215Servo(port, servo_id)
        self._config = config
        self._state: ServoState | None = None

    def open(self) -> None:
        """打开串口连接，不写入配置或切换使能状态。"""
        self._servo.open()

    def close(self) -> None:
        """清除状态快照并关闭串口连接。"""
        self._state = None
        self._servo.close()

    def ping(self) -> None:
        """检查舵机通信，失败时向上层抛出异常。"""
        self._servo.ping()

    def initialize(self) -> None:
        """在已打开的连接上按配置同步位置模式的运动参数，只写有差异的项。"""
        state = self.read()
        if state.mode != ServoMode.POSITION:
            raise RuntimeError("夹爪运动参数初始化仅支持位置模式")

        config = self._config
        if state.torque != config.torque_limit:
            self.set_torque_limit(config.torque_limit)
        if state.acceleration != config.acceleration:
            self.set_acceleration(config.acceleration)
        if state.goal_speed != config.speed:
            self.set_speed(config.speed)

    def read(self) -> ServoState:
        """读取一次舵机反馈，换算夹爪开度并更新状态快照。"""
        self._state = None
        self._state = self._with_opening(self._servo.read())
        return self._state

    def _with_opening(self, sample: ServoState) -> ServoState:
        """用当前标定换算已有反馈的开度，不重新读取串口。"""
        closed = self._config.closed_count
        span = self._config.target_open_count - closed
        opening = None
        # 步进模式反馈的是步差，无法用于换算绝对开度。
        if sample.mode != ServoMode.STEP and span != 0:
            opening = (sample.position - closed) / span
            opening = min(1.0, max(0.0, opening))

        return replace(sample, opening=opening)

    @property
    def state(self) -> ServoState | None:
        """返回最近一次有效快照，不访问串口。"""
        return self._state

    def set_speed(self, speed: int) -> None:
        """设置位置模式的速度上限，speed 为 0～32767 的寄存器原值。"""
        self._state = None
        self._servo.set_speed(speed)
        actual = self.read().goal_speed
        if actual != speed:
            raise RuntimeError(f"速度上限应为 {speed}，回读 {actual}")
        self._config.speed = speed

    def set_acceleration(self, acceleration: int) -> None:
        """设置加减速度，acceleration 为 0～254 的寄存器原值。"""
        self._state = None
        self._servo.set_acceleration(acceleration)
        actual = self.read().acceleration
        if actual != acceleration:
            raise RuntimeError(f"加速度应为 {acceleration}，回读 {actual}")
        self._config.acceleration = acceleration

    def set_torque_limit(self, limit: int) -> None:
        """设置运行限矩，limit 范围为 0～1000，每格 0.1%。"""
        self._state = None
        self._servo.set_torque_limit(limit)
        actual = self.read().torque
        if actual != limit:
            raise RuntimeError(f"运行限矩应为 {limit}，回读 {actual}")
        self._config.torque_limit = limit

    def _move_to(self, position: int) -> ServoState:
        """下发一次编码器目标，返回指令后的首帧反馈。"""
        state = self._state or self.read()
        config = self._config
        self._state = None
        self._servo.move(position, config.speed, config.acceleration, mode=state.mode)
        return self.read()

    def move(self, opening: float) -> bool:
        """按标定开度运动，持续回读直到到位或连续 3 帧负载超过 10% 后失能。

        opening: 归一化工作开度，0.0 全闭，1.0 张开到配置的指尖间距。
        写入位置可能使舵机上力。
        正常到位返回 True，超载并确认失能后返回 False。
        """
        if not 0.0 <= opening <= 1.0:
            raise ValueError("目标开度须在 0.0～1.0 之间")

        config = self._config
        span = config.target_open_count - config.closed_count
        if span == 0:
            raise ValueError("夹爪全闭位置与张开目标重合")
        position = round(config.closed_count + opening * span)
        return self._move_and_wait(position)

    def _move_and_wait(
        self, position: int, check: Callable[[ServoState], None] | None = None
    ) -> bool:
        overload_frames = 0
        state = self._move_to(position)
        while True:
            if check is not None:
                check(state)
            overload_frames = (
                overload_frames + 1 if state.load > self._LOAD_LIMIT else 0
            )
            if overload_frames >= self._OVERLOAD_FRAMES:
                self.disable()
                _log.warning(
                    "夹爪连续 %d 帧超载，已失能，触发帧 load=%d current=%d "
                    "speed=%d position=%d goal=%d",
                    overload_frames,
                    state.load,
                    state.current,
                    state.speed,
                    state.position,
                    state.goal,
                )
                return False
            # 到位帧负载偏高时继续采样，等负载恢复或确认超载。
            at_target = abs(state.position - position) <= self._POSITION_TOLERANCE
            if (
                not overload_frames
                and at_target
                and not state.moving
                and not state.speed
            ):
                return True
            time.sleep(0.01)
            state = self.read()

    def grip(self) -> None:
        """按当前全闭标定点减 100 格夹持，沿用运行限矩，回读一次后返回。"""
        self._move_to(self._config.grip_count)

    def reset(self) -> None:
        """张开夹爪，然后按配置同步一次运动参数。"""
        self.move(1.0)
        self.initialize()

    def calibrate_speed(
        self,
        distance_mm: float,
        target_speed_mm_s: float,
        *,
        on_phase: Callable[[str], None] | None = None,
        cancelled: Callable[[], bool] | None = None,
    ) -> SpeedCalibration:
        """空爪从工作开度夹紧一次，失能后校正速度上限并回读。

        distance_mm 为当前工作张开距离，target_speed_mm_s 为目标全程平均速度。
        计时从下发夹持指令到首次读到全闭附近的 20% 负载，包含加减速。
        """
        config = self._config
        old_speed = config.speed
        if distance_mm <= 0 or target_speed_mm_s <= 0 or old_speed <= 0:
            raise ValueError("校正距离和速度须为正数")
        if config.target_open_count <= config.closed_count + self._POSITION_TOLERANCE:
            raise ValueError("校正需要有效的张开行程")
        if config.torque_limit != SPEED_CALIBRATION_LOAD:
            raise ValueError("速度校正需将运行限矩配置为 20%")
        before = self.read()
        if before.mode != ServoMode.POSITION or before.fault:
            raise RuntimeError("速度校正需要舵机处于无故障的位置模式")

        def check(state: ServoState) -> None:
            if cancelled and cancelled():
                raise InterruptedError("速度校正已停止")
            if time.monotonic() >= deadline:
                raise TimeoutError("速度校正超时，未确认张开到位或夹紧负载")
            if (
                state.mode != ServoMode.POSITION
                or state.fault
                or state.torque != config.torque_limit
                or state.offset != before.offset
            ):
                raise RuntimeError("速度校正期间舵机模式、故障状态或限矩异常")

        if before.enabled:
            self.disable()
        if before.torque != config.torque_limit:
            self.set_torque_limit(config.torque_limit)
        if on_phase:
            on_phase("opening")
        deadline = time.monotonic() + self._SPEED_TIMEOUT
        check(self.state)
        released = False
        try:
            if not self._move_and_wait(config.target_open_count, check):
                released = True  # 张开超载已由运动循环失能。
                raise RuntimeError("速度校正张开时超载，已失能")
            if on_phase:
                on_phase("closing")
            check(self.state)
            started = time.monotonic()
            deadline = started + self._SPEED_TIMEOUT
            # 正常夹持越过全闭点加压。不能用 move(0)，它在 10% 负载时会卸力。
            state = self._move_to(config.grip_count)
            while True:
                elapsed = time.monotonic() - started
                check(state)
                if state.load >= SPEED_CALIBRATION_LOAD:
                    if state.position > config.closed_count + self._POSITION_TOLERANCE:
                        raise RuntimeError(
                            "夹爪未到全闭位置已达到 20% 负载，请检查遮挡"
                        )
                    if (
                        not state.enabled
                        or state.goal != config.grip_count
                        or state.goal_speed != old_speed
                        or state.acceleration != config.acceleration
                    ):
                        raise RuntimeError("夹持目标或运动参数回读不符")
                    break
                time.sleep(0.005)
                state = self.read()
        finally:
            if not released:
                self.disable()

        new_speed = round(old_speed * elapsed * target_speed_mm_s / distance_mm)
        if not 1 <= new_speed <= 32767:
            raise ValueError("校正速度超出舵机可用范围")
        if cancelled and cancelled():
            raise InterruptedError("速度校正已停止")
        self.set_speed(new_speed)
        return SpeedCalibration(
            distance_mm,
            elapsed,
            distance_mm / elapsed,
            old_speed,
            new_speed,
            state.load,
        )

    def calibrate(
        self,
        *,
        on_phase: Callable[[str], None] | None = None,
        cancelled: Callable[[], bool] | None = None,
    ) -> tuple[int, int]:
        """空爪寻端，返回实测全闭点和机械全开点，保持失能。

        只更新传入的内存配置。调用前须确保整个开合行程无遮挡。
        on_phase 在开始寻找全闭、全开端点前分别收到 closing、opening。
        cancelled 返回真时中断寻端，仍执行失能和运动参数恢复。
        """
        before = self.read()
        if before.mode != ServoMode.POSITION or before.fault:
            raise RuntimeError("标定需要舵机处于无故障的位置模式")

        config = self._config
        direction = 1 if config.open_count >= config.closed_count else -1
        limit = min(before.torque, config.torque_limit, 100)  # 最高 10%
        if limit <= 0:
            raise ValueError("标定需要非零运行限矩")

        # 临时参数只写舵机 RAM，不改变调用方配置的运动参数。
        if before.enabled:
            self.disable()
        try:
            if before.torque != limit:
                self._servo.set_torque_limit(limit)
            if on_phase is not None:
                on_phase("closing")
            closed = self._seek_endpoint(-direction, limit, cancelled)
            self.disable()
            if on_phase is not None:
                on_phase("opening")
            opened = self._seek_endpoint(direction, limit, cancelled)
        finally:
            self.disable()
            restored = self._restore_motion_settings(before)

        minimum, maximum = CALIBRATION_SPAN
        span = direction * (opened - closed)
        if not minimum <= span <= maximum:
            raise RuntimeError(f"标定行程 {span} 格超出 {minimum}～{maximum} 格")

        config.closed_count, config.open_count = closed, opened
        self._state = self._with_opening(restored)
        return closed, opened

    def _seek_endpoint(
        self, direction: int, limit: int, cancelled: Callable[[], bool] | None
    ) -> int:
        """小步寻端，同一步内连续 20 帧位置不变时记录端点。"""
        state = self.read()
        speed = min(self._config.speed or 100, 100)
        acceleration = min(self._config.acceleration or 5, 5)
        # 寻端覆盖完整机械行程，并留一步用于确认止挡。
        travel = CALIBRATION_SPAN[1] + self._CALIBRATION_STEP
        low = max(0, state.low, state.position - travel)
        high = min(4095, state.high, state.position + travel)
        target = None
        last_position = None
        still_frames = 0
        deadline = time.monotonic() + self._CALIBRATION_TIMEOUT
        while time.monotonic() < deadline:
            if cancelled is not None and cancelled():
                raise InterruptedError("标定已停止")
            if state.mode != ServoMode.POSITION or state.fault or state.torque != limit:
                raise RuntimeError("标定期间舵机模式、故障状态或限矩异常")
            if not low <= state.position <= high:
                raise RuntimeError("标定位置超出搜索范围")

            if target is not None and (not state.enabled or state.goal != target):
                # 首帧可能仍是上一步的反馈。
                still_frames = 0
            elif (
                target is None
                or abs(target - state.position) <= self._POSITION_TOLERANCE
            ):
                step = state.position + direction * self._CALIBRATION_STEP
                next_target = max(low, min(step, high))
                if next_target == target or next_target == state.position:
                    raise RuntimeError("已到搜索边界，未检测到夹爪端点")
                target = next_target
                self._servo.move(target, speed, acceleration, mode=state.mode)
                still_frames = 0
            else:
                still_frames = (
                    still_frames + 1 if state.position == last_position else 1
                )
                last_position = state.position
                if still_frames >= self._CALIBRATION_STILL_FRAMES:
                    return state.position

            time.sleep(0.01)
            state = self.read()
        raise TimeoutError("夹爪自动寻端超时")

    def _restore_motion_settings(self, before: ServoState) -> ServoState:
        """失能后恢复标定前的速度、加速度和运行限矩。"""
        state = self.read()
        if state.enabled or state.mode != ServoMode.POSITION:
            raise RuntimeError("未确认位置模式下已失能，停止恢复运动参数")
        if state.goal_speed != before.goal_speed:
            self._servo.set_speed(before.goal_speed)
        if state.acceleration != before.acceleration:
            self._servo.set_acceleration(before.acceleration)
        if state.torque != before.torque:
            self._servo.set_torque_limit(before.torque)
        restored = self.read()
        if (
            restored.enabled
            or restored.fault
            or restored.goal_speed != before.goal_speed
            or restored.acceleration != before.acceleration
            or restored.torque != before.torque
        ):
            raise RuntimeError("未确认标定后已失能并恢复运动参数")
        return restored

    def enable(self) -> None:
        """使能夹爪并回读确认，沿用舵机已有的目标位置和运行限矩。"""
        self._state = None
        self._servo.enable()
        self._confirm_enabled(True)

    def disable(self) -> None:
        """失能夹爪并回读确认，保持串口连接。"""
        self._state = None
        self._servo.disable()
        self._confirm_enabled(False)

    def _confirm_enabled(self, expected: bool) -> None:
        """通过实测反馈确认扭矩开关状态。"""
        if self.read().enabled == expected:
            return

        # 2080 的使能位可能滞后一帧，只补读，不重发开关指令。
        time.sleep(0.003)
        if self.read().enabled != expected:
            action = "使能" if expected else "失能"
            raise RuntimeError(f"连续两次回读未确认夹爪{action}")
