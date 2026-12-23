"""一次操作持有一次完整的控制权，检查与保持互相独立。"""

import logging

from pydantic import BaseModel, ConfigDict, field_validator

from vla_datacenter.configs import SDKProfile, Side, get_arms
from vla_datacenter.drivers.arm import ArmBusy, ArmNotReady, create_arm
from vla_datacenter.drivers.arm.control import control_session
from vla_datacenter.drivers.arm.mit_probe import ModeReport, NeroMITProbe
from vla_datacenter.runtime.devices import open_devices


class ArmInitialization(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True, frozen=True)
    confirmed: bool
    enable_hold_confirmed: bool

    @field_validator("confirmed", "enable_hold_confirmed")
    @classmethod
    def require_confirmation(cls, value: bool) -> bool:
        if not value:
            raise ValueError("请确认原任务已终止、现场已支撑并允许使能和原位保持")
        return value


def initialize_arm(side: Side, command: ArmInitialization) -> None:
    """只在人工确认后初始化所选臂，连接关闭后再释放锁。"""
    if command.confirmed is not True or command.enable_hold_confirmed is not True:
        raise ArmNotReady("初始化需要人工确认使能和原位保持")
    config = get_arms()[side]
    with control_session(config.channel) as (lease,):
        arm = create_arm(config.channel, firmware=config.sdk_profile)
        try:
            arm.open(lease=lease, manual_mode=False)
            arm.initialize(config.firmware_version)
            lease.verify()
        except (ArmNotReady, ArmBusy):
            raise
        except Exception as exc:
            logging.getLogger(__name__).exception("%s 机械臂初始化中断", config.channel)
            raise RuntimeError("机械臂初始化通信异常") from exc
        finally:
            arm.close()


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
    with control_session(config.channel) as (lease,):
        arm = NeroMITProbe(config.channel, firmware=config.sdk_profile)
        try:
            arm.open(lease=lease, manual_mode=False)
            return arm.run(config.firmware_version, lease.verify)
        finally:
            arm.close()
