from vla_datacenter.configs import SDKProfile

from .base import Arm
from .nero import NeroArm


def create_arm(channel: str, *, firmware: SDKProfile) -> Arm:
    """按单侧配置创建独立实例，等到 open 时再申请控制权和连接。"""
    return NeroArm(channel, firmware=firmware)
