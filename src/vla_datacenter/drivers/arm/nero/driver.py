"""单臂设备操作。控制锁与 SDK 连接随 open/close 成对管理。"""

from collections.abc import Callable
from contextlib import ExitStack
from typing import TYPE_CHECKING

from vla_datacenter.types.arm import ArmSample, ArmState
from vla_datacenter.types.nero import FIRMWARE, MotorPower
from vla_datacenter.utils.control_lock import ControlLease, control_session

from ..base import ArmNotReady
from . import limits, state
from .sdk import NeroSDKAdapter

if TYPE_CHECKING:
    from vla_datacenter.drivers.gripper import AgxGripper


class NeroArm:
    def __init__(self, channel: str, *, firmware: str):
        if firmware not in FIRMWARE:
            raise ValueError(f"不支持的 NERO 驱动配置 {firmware}")
        self.channel = channel
        self.firmware = firmware
        self._sdk = NeroSDKAdapter(channel, firmware)
        self._lease: ControlLease | None = None
        self._resources = ExitStack()

    def open(
        self, *, lease: ControlLease | None = None, manual_mode: bool = True
    ) -> None:
        if self._lease is not None:
            raise RuntimeError("机械臂已连接")
        with ExitStack() as stack:
            if lease is None:
                (lease,) = stack.enter_context(control_session(self.channel))
            else:
                if lease.channel != self.channel:
                    raise ArmNotReady("控制权与当前机械臂通道不符")
                lease.verify()
            self._sdk.open(manual_mode=manual_mode)
            stack.callback(self._sdk.close)
            self._resources = stack.pop_all()
            self._lease = lease

    def close(self) -> None:
        self._lease = None
        self._resources.close()

    def verify_control(self) -> None:
        if self._lease is None:
            raise ArmNotReady("机械臂未连接或未取得控制锁")
        self._lease.verify()

    def verify_firmware(self) -> str:
        return self._sdk.verify_firmware()

    def poll_state(self) -> ArmState | None:
        return state.poll_state(self._sdk)

    def read(self) -> ArmState:
        """读取实际七轴反馈。初始化、使能和失能前后均可使用。"""
        current = self.poll_state()
        if current is None:
            raise ArmNotReady(f"{self.channel} 七轴反馈中断")
        return current

    def poll(self, *, allow_unreached_j: bool = False) -> ArmSample | None:
        current = self.poll_state()
        if current is None:
            return None
        return state.control_sample(
            current, self.channel, allow_unreached_j=allow_unreached_j
        )

    def sample(self, *, allow_unreached_j: bool = False) -> ArmSample:
        return state.control_sample(
            self.read(), self.channel, allow_unreached_j=allow_unreached_j
        )

    def enable(self) -> None:
        """单次请求七轴使能，不修改模式或发送关节目标。"""
        self.verify_control()
        self._sdk.set_power(MotorPower.ENABLE)

    def disable(self) -> None:
        """单次请求七轴失能，不自动执行保持或回位。"""
        self.verify_control()
        self._sdk.set_power(MotorPower.DISABLE)

    def clear_error(self) -> None:
        self.verify_control()
        self._sdk.clear_error()

    def auto_mode_enabled(self) -> bool:
        return self._sdk.auto_mode_enabled()

    def prepare_initialization(self) -> None:
        self.verify_control()
        self._sdk.prepare_initialization(self.verify_control)

    def request_feedback(self) -> bool:
        self.verify_control()
        return self._sdk.request_feedback()

    def motor_velocities(self) -> tuple[tuple[float, float] | None, ...]:
        return self._sdk.motor_velocities()

    def select_mit(self) -> None:
        self.verify_control()
        self._sdk.select_mit()

    def create_master_gripper(self, check: Callable[[], None]) -> "AgxGripper":
        return self._sdk.create_master_gripper(check)

    def validate_target(self, target: tuple[float, ...], margin: float = 0.0) -> None:
        limits.validate_target(self.channel, self._sdk.joint_limits(), target, margin)

    def move_mit(
        self,
        target: tuple[float, ...],
        *,
        check: Callable[[], None],
        kp: float = 10.0,
        kd: float = 0.8,
        torque: tuple[float, ...] = (0.0,) * 7,
    ) -> None:
        self.validate_target(target)
        if not 0 < kp <= 10 or not 0 < kd <= 0.8:
            raise ArmNotReady("MIT 刚度或阻尼异常")
        if len(torque) != 7 or any(not -16 <= t <= 16 for t in torque):
            raise ArmNotReady("重力补偿力矩无效")
        self._sdk.move_mit(target, check=check, kp=kp, kd=kd, torque=torque)
