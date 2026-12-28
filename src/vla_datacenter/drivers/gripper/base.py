"""夹爪通用驱动接口和各设备的状态快照。"""

from collections.abc import Callable
from dataclasses import dataclass
from typing import Protocol, runtime_checkable

from vla_datacenter.drivers.base import DeviceDriver


@dataclass(frozen=True, slots=True)
class AgxState:
    """AGX 夹爪单次采样的不可变快照。"""

    timestamp: float
    angle_deg: float
    force_n: float
    status: int
    opening: float | None = None  # 归一化开度，0 全闭，1 全开，未换算时为 None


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
    opening: float | None = None  # 工作开度，0 全闭，1 张开到目标，未换算时为 None


@runtime_checkable
class Gripper[State](DeviceDriver, Protocol):
    """夹爪通用接口。上层根据配置分配主从角色。"""

    @property
    def state(self) -> State | None:
        """返回最近一次采样结果，不访问设备。无有效快照时返回 None。"""
        ...

    def read(self) -> State:
        """读取设备反馈，更新并返回状态快照。"""
        ...

    def enable(self) -> None:
        """使能夹爪。"""
        ...

    def disable(self) -> None:
        """失能夹爪。"""
        ...

    def move(self, opening: float) -> bool:
        """0.0 全闭，1.0 张开到目标。到位返回 True，超载失能返回 False。"""
        ...

    def grip(self) -> None:
        """下发夹持指令，允许带载保持。"""
        ...

    def reset(self) -> None:
        """张开夹爪并同步运动参数。"""
        ...

    def calibrate(self) -> tuple[int, int]:
        """自动标定行程，依次返回全闭和全开的编码器计数。"""
        ...


MasterSample = AgxState
FollowerGripper = Gripper


@runtime_checkable
class MasterGripper(DeviceDriver, Protocol):
    """影子模式手柄，复用机械臂连接读取反馈和设置回弹力。"""

    def check(self) -> None: ...

    def wait_for_update(self, previous: float, deadline: float) -> None: ...

    def read(self) -> MasterSample: ...

    def spring(self, angle: float, force: float, ready: Callable[[], None]) -> None: ...
