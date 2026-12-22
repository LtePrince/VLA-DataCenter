"""一次操作持有一次完整的控制权，检查与保持互相独立。"""

from vla_datacenter.configs import SDKProfile, get_arms
from vla_datacenter.drivers.arm import create_arm
from vla_datacenter.drivers.arm.control import check_old_controllers, control_lock
from vla_datacenter.drivers.arm.mit_probe import ModeReport, NeroMITProbe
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


def probe_left_mit() -> ModeReport:
    """按左臂配置单独检查模式切换，断开连接后再释放锁。"""
    config = get_arms()["left"]
    check_old_controllers()
    with control_lock(config.channel) as lease:
        arm = NeroMITProbe(config.channel, firmware=config.sdk_profile)

        def verify():
            check_old_controllers()
            lease.verify()

        try:
            arm.open(lease=lease, manual_mode=False)
            return arm.run(config.firmware_version, verify)
        finally:
            arm.close()
