"""一次操作持有一次完整的控制权，检查与保持互相独立。"""

from vla_datacenter.drivers.arm import NeroArm
from vla_datacenter.runtime.devices import open_devices


def check_control(channel: str, firmware: str) -> tuple[float, ...]:
    arm = NeroArm(channel, firmware=firmware)
    with open_devices(arm):
        return arm.check_control()


def hold_current(channel: str, firmware: str, duration_s: float) -> tuple[float, ...]:
    arm = NeroArm(channel, firmware=firmware)
    with open_devices(arm):
        return arm.hold_current(duration_s)
