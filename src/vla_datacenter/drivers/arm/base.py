"""单臂控制接口和同一轮反馈的只读快照。"""

from collections.abc import Callable
from dataclasses import dataclass
from typing import TYPE_CHECKING, Protocol, runtime_checkable

from vla_datacenter.configs import Side
from vla_datacenter.drivers.base import DeviceDriver

from .control import ControlLease

if TYPE_CHECKING:
    from vla_datacenter.drivers.gripper import MasterGripper


class ArmNotReady(RuntimeError):
    """控制器或反馈不满足当前操作条件。"""


@dataclass(frozen=True)
class ArmSample:
    angles: tuple[float, ...]
    status_time: float
    angle_times: tuple[float, ...]
    oldest_time: float
    mode_feedback: str

    @property
    def mit(self) -> bool:
        return self.mode_feedback == "MOVE_MIT"


@runtime_checkable
class Arm(DeviceDriver, Protocol):
    """每个实例对应一条独立的机械臂通道，关节角单位为弧度。"""

    channel: str
    firmware: str

    def open(
        self, *, lease: ControlLease | None = None, manual_mode: bool = True
    ) -> None:
        """借用的锁由调用方释放。manual_mode 禁止驱动自动切换运动模式。"""
        ...

    def initialize(
        self, expected_version: str, *, side: Side | None = None
    ) -> ArmSample:
        """按需使能并短时持位，返回最后一帧实测反馈。未指定侧别时执行严格检查。"""
        ...

    def verify_firmware(self) -> str: ...

    def poll(self, *, allow_unreached_j: bool = False) -> ArmSample | None:
        """反馈未到齐时返回 None。可按任务允许 MOVE_J 上报未到位。"""
        ...

    def sample(self, *, allow_unreached_j: bool = False) -> ArmSample:
        """要求本轮七轴反馈完整有效。"""
        ...

    def validate_target(
        self, target: tuple[float, ...], margin: float = 0.0
    ) -> None: ...

    def command(
        self,
        target: tuple[float, ...],
        *,
        check: Callable[[], None],
        kp: float = 10.0,
        kd: float = 0.8,
        torque: tuple[float, ...] = (0.0,) * 7,
    ) -> None:
        """逐轴发送 MIT 目标，每轴发送前调用 check。"""
        ...

    def check_control(self) -> tuple[float, ...]: ...

    def hold_current(self, duration_s: float = 1.0) -> tuple[float, ...]: ...

    def create_master_gripper(self, check: Callable[[], None]) -> "MasterGripper": ...
