"""单臂访问入口和按通道执行的 CLI 操作。"""

from dataclasses import dataclass

from vla_datacenter.configs import ArmConfig, SDKProfile, Side
from vla_datacenter.drivers.arm import InitializableArm, create_arm
from vla_datacenter.runtime.devices import open_devices

from . import hold
from .feedback import JointSnapshot, read_joints
from .parameters import ParameterSnapshot, query_parameters


@dataclass(frozen=True, slots=True)
class ArmEndpoint:
    """一只机械臂的配置和访问入口，不缓存活动连接。"""

    side: Side
    config: ArmConfig

    def create_driver(self) -> InitializableArm:
        return create_arm(self.config.channel, firmware=self.config.sdk_profile)

    def read_joints(self) -> JointSnapshot:
        return read_joints(self.side, config=self.config)

    def query_parameters(self) -> ParameterSnapshot:
        return query_parameters(self.side, config=self.config)

    def check_control(self) -> tuple[float, ...]:
        return check_control(self.config.channel, self.config.sdk_profile)

    def hold_current(self, duration_s: float) -> tuple[float, ...]:
        return hold_current(self.config.channel, self.config.sdk_profile, duration_s)


def check_control(channel: str, firmware: SDKProfile) -> tuple[float, ...]:
    arm = create_arm(channel, firmware=firmware)
    with open_devices(arm):
        return hold.stationary_sample(arm).angles


def hold_current(
    channel: str, firmware: SDKProfile, duration_s: float
) -> tuple[float, ...]:
    arm = create_arm(channel, firmware=firmware)
    with open_devices(arm):
        return hold.hold_current(arm, duration_s)
