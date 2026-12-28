"""单臂初始化命令和持有控制锁期间的连接管理。"""

import logging

from pydantic import BaseModel, ConfigDict, field_validator

from vla_datacenter.drivers.arm import ArmBusy, ArmNotReady, ArmSample
from vla_datacenter.drivers.arm.control import control_session

from .endpoint import ArmEndpoint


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


def initialize_arm(endpoint: ArmEndpoint) -> ArmSample:
    """只在 Manager 核对人工确认且占用手动操作权限后调用。"""
    config = endpoint.config
    with control_session(config.channel) as (lease,):
        arm = endpoint.create_driver()
        try:
            arm.open(lease=lease, manual_mode=False)
            sample = arm.initialize(config.firmware_version, side=endpoint.side)
            lease.verify()
            return sample
        except (ArmNotReady, ArmBusy):
            raise
        except Exception as exc:
            logging.getLogger(__name__).exception("%s 机械臂初始化中断", config.channel)
            raise RuntimeError("机械臂初始化通信异常") from exc
        finally:
            arm.close()
