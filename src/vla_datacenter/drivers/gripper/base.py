"""一只夹爪对应一个驱动对象。主端只读，从端另有受限位置指令。"""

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
    position: int
    goal: int
    enabled: bool
    torque: int
    offset: int
    low: int
    high: int
    load: int
    voltage: float
    temperature: int
    moving: bool


@runtime_checkable
class Gripper[State](DeviceDriver, Protocol):
    def read(self) -> State:
        """读取一次有效反馈，异常时抛出错误。"""
        ...


@runtime_checkable
class MasterGripper(Gripper[MasterSample], Protocol):
    def check(self) -> None:
        """校验控制权和共享连接。"""
        ...

    def wait_for_update(self, previous: float, deadline: float) -> None: ...


@runtime_checkable
class FollowerGripper(Gripper[ServoState], Protocol):
    def move(self, position: int, ready: Callable[[], None]) -> None:
        """仅跟随模式可写，发送前必须再次确认控制权和反馈时效。"""
        ...
