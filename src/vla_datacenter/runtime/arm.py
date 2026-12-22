"""一次操作持有一次完整的控制权，检查与保持互相独立。"""

from vla_datacenter.configs import SDKProfile
from vla_datacenter.drivers.arm import create_arm
from vla_datacenter.runtime.devices import open_devices


def check_control(channel: str, firmware: SDKProfile) -> tuple[float, ...]:
    arm = create_arm(channel, firmware=firmware)
    with open_devices(arm):
        return arm.check_control()


def hold_current(
    channel: str, firmware: SDKProfile, duration_s: float
) -> tuple[float, ...]:
    arm = create_arm(channel, firmware=firmware)
    with open_devices(arm):
        return arm.hold_current(duration_s)
