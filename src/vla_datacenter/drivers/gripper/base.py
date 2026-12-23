"""一只夹爪对应一个驱动对象。主端可选低力回弹，从端使用受限位置指令。"""

from collections.abc import Callable
from dataclasses import dataclass
from typing import Protocol, runtime_checkable

from vla_datacenter.drivers.base import DeviceDriver


@dataclass(frozen=True, slots=True)
class MasterSample:
    timestamp: float
    angle_deg: float
    force_n: float
    status: int


@dataclass(frozen=True, slots=True)
class ServoState:
    """舵机状态快照。位置以编码器计数表示，限矩以 0.1% 为单位。"""

    position: int  # 56～57，编码器实测位置
    goal: int  # 42～43，写入的目标位置
    enabled: bool  # 40，扭矩是否使能
    torque: int  # 48～49，当前运行限矩
    offset: int  # 31～32，零点偏移原值
    low: int  # 9～10，位置下限
    high: int  # 11～12，位置上限
    load: int  # 60～61，去除方向位后的负载幅值，单位为 0.1%
    voltage: float  # 62，供电电压，单位为 V
    temperature: int  # 63，内部温度，单位为 ℃
    moving: bool  # 66，是否正在运动
    speed: int = 0  # 58～59，带方向的实测速度，保留舵机速度单位
    current: int = 0  # 69～70，带方向的电流读数，每格 6.5 mA
    feedback_goal: int = 0  # 67～68，舵机内部反馈目标，可能与 goal 不同
    load_reverse: bool = False  # 60～61，负载方向位 bit 10
    max_torque: int = 0  # 16～17，上电时用于初始化运行限矩的最大扭矩

    model: int | None = None  # 3～4，按小端合读的型号标识
    servo_id: int | None = None  # 5，舵机总线 ID
    mode: int = 0  # 33，0 位置伺服，1 恒速，2 开环 PWM，3 步进
    acceleration: int = 0  # 41，加减速度设定原值
    goal_pwm: int = 0  # 44～45，开环 PWM 设定原值，含方向位
    goal_speed: int = 0  # 46～47，运行速度设定原值，含方向位
    pending: bool = False  # 64，是否有待执行的异步写指令
    fault: int = 0  # 65，舵机故障位掩码，保留同时出现的各项故障
    opening: float | None = None  # 归一化开度，0 全闭，1 全开，未换算时为 None

    def check_hold(self, before: "ServoState", *, require_enabled: bool) -> None:
        """核对接管时的原位回读。目标必须精确匹配，测量量按使能状态检查。"""

        def reject(detail: str) -> None:
            error = RuntimeError(f"左夹爪原位接管失败，{detail}")
            error.add_note(f"接管前 {before}，回读 {self}")
            raise error

        target = before.position
        if self.goal != target:
            reject(f"目标应为 {target}，回读 {self.goal}")
        if require_enabled and not self.enabled:
            reject("未确认使能")
        for name, old, new in (
            ("限矩", before.torque, self.torque),
            ("最大限矩", before.max_torque, self.max_torque),
            ("零点偏移", before.offset, self.offset),
            ("下限", before.low, self.low),
            ("上限", before.high, self.high),
        ):
            if old != new:
                reject(f"{name}从 {old} 变为 {new}")
        if not 11.7 <= self.voltage <= 13 or abs(self.voltage - before.voltage) > 0.11:
            reject(f"电压从 {before.voltage} 变为 {self.voltage} V")
        if (
            not 15 <= self.temperature <= 41
            or abs(self.temperature - before.temperature) > 1
        ):
            reject(f"温度从 {before.temperature} 变为 {self.temperature} °C")
        if self.moving or self.speed:
            reject(f"夹爪未静止，移动标志 {int(self.moving)}，速度 {self.speed}")
        # 仍卸力时，必须确认目标与实测完全一致才能显式使能。
        tolerance = 1 if self.enabled else 0
        if (
            abs(self.position - target) > tolerance
            or abs(self.feedback_goal - target) > tolerance
        ):
            reject(
                f"目标 {target}，实测 {self.position}，反馈目标 {self.feedback_goal}"
            )
        if self.load > (30 if self.enabled else 0) or abs(self.current) > (
            30 if self.enabled else 4
        ):
            reject(f"负载 {self.load}，电流读数 {self.current}，超过接管限制")


@runtime_checkable
class Gripper[State](DeviceDriver, Protocol):
    def read(self) -> State:
        """读取一次有效反馈，异常时抛出错误。"""
        ...


@runtime_checkable
class MasterGripper(Gripper[MasterSample], Protocol):
    def spring(self, angle: float, force: float, ready: Callable[[], None]) -> None:
        """按标定的休止位发送一次示教回弹指令。"""
        ...

    def check(self) -> None:
        """校验控制权和共享连接。"""
        ...

    def wait_for_update(self, previous: float, deadline: float) -> None: ...


@runtime_checkable
class FollowerGripper(Gripper[ServoState], Protocol):
    def set_torque_limit(
        self, state: ServoState, limit: int, ready: Callable[[], None]
    ) -> None:
        """仅在接管后调整运行限矩，回读确认后才返回。"""
        ...

    def engage(self, state: ServoState, ready: Callable[[], None]) -> None:
        """仅在请求管理使能时使用，退出时由驱动核对卸力。"""
        ...

    def release(self) -> None:
        """卸力并确认本次接管的夹爪，保留排他连接。"""
        ...

    def move(
        self, position: int, ready: Callable[[], None], *, tracking: bool = False
    ) -> None:
        """写入前核对控制权与反馈时效。已接管的托管夹爪可使用跟随速度。"""
        ...
