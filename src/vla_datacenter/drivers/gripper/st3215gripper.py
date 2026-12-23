"""基于 ST3215 舵机的夹爪驱动。"""

import time
from dataclasses import replace

from vla_datacenter.configs.st3215gripper import ST3215GripperConfig
from vla_datacenter.types.st3215 import ServoMode

from .base import ServoState
from .st3215servo import ST3215Servo


class ST3215Gripper:
    """管理单个夹爪的舵机连接、配置和状态快照。"""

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
        sample = self._servo.read()

        closed = self._config.closed_count
        span = self._config.open_count - closed
        opening = None
        # 步进模式反馈的是步差，无法用于换算绝对开度。
        if sample.mode != ServoMode.STEP and span != 0:
            opening = (sample.position - closed) / span
            opening = min(1.0, max(0.0, opening))

        self._state = replace(sample, opening=opening)
        return self._state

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

    def move(self, opening: float) -> None:
        """下发目标开度并回读一次，不等待到位。

        opening: 归一化开度，0.0 全闭，1.0 全开。写入位置可能使舵机上力。
        """
        if not 0.0 <= opening <= 1.0:
            raise ValueError("目标开度须在 0.0～1.0 之间")

        config = self._config
        span = config.open_count - config.closed_count
        if span == 0:
            raise ValueError("夹爪全闭与全开标定位置重合")
        position = round(config.closed_count + opening * span)

        state = self._state or self.read()
        self._state = None
        self._servo.move(position, config.speed, config.acceleration, mode=state.mode)
        self.read()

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
