"""单臂控制、上电操作和末端设备的独立接口。"""

from collections.abc import Callable
from typing import TYPE_CHECKING, Protocol, runtime_checkable

from vla_datacenter.drivers.base import DeviceDriver
from vla_datacenter.types.arm import ArmSample, ArmState
from vla_datacenter.utils.control_lock import ControlLease

if TYPE_CHECKING:
    from vla_datacenter.drivers.gripper import MasterGripper


class ArmNotReady(RuntimeError):
    """控制器或反馈不满足当前操作条件。"""


class FeedbackUnavailable(RuntimeError):
    """无法从指定通道取得完整、新鲜的七轴角度。"""


class ParameterUnavailable(RuntimeError):
    """无法取得任何有效的电机参数。"""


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

    def verify_control(self) -> None: ...

    def verify_firmware(self) -> str: ...

    def poll_state(self) -> ArmState | None:
        """读取控制状态，未收到完整反馈时返回 None。"""
        ...

    def read(self) -> ArmState:
        """读取完整控制状态，允许尚未使能。"""
        ...

    def poll(self, *, allow_unreached_j: bool = False) -> ArmSample | None:
        """控制采样需要 CAN 来源和全轴使能。反馈未到齐时返回 None。"""
        ...

    def sample(self, *, allow_unreached_j: bool = False) -> ArmSample:
        """要求本轮运动反馈完整有效。"""
        ...

    def enable(self) -> None:
        """发送一次全轴使能请求。通过 read().enabled 确认实际反馈。"""
        ...

    def disable(self) -> None:
        """发送一次全轴失能请求。通过 read().enabled 确认实际反馈。"""
        ...

    def clear_error(self) -> None: ...

    def auto_mode_enabled(self) -> bool: ...

    def validate_target(
        self, target: tuple[float, ...], margin: float = 0.0
    ) -> None: ...

    def move_mit(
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


class InitializableArm(Arm, Protocol):
    """仅单臂初始化需要的设备操作，接管顺序由运行层决定。"""

    def prepare_initialization(self) -> None: ...

    def request_feedback(self) -> bool: ...

    def motor_velocities(self) -> tuple[tuple[float, float] | None, ...]:
        """逐轴返回最近一次高速反馈的时间戳和角速度，未收到的轴为 None。"""
        ...

    def select_mit(self) -> None: ...


@runtime_checkable
class EffectorProvider(Protocol):
    """允许末端设备借用已有连接，生命周期由机械臂管理。"""

    def create_master_gripper(self, check: Callable[[], None]) -> "MasterGripper": ...
