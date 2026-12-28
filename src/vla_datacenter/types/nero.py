"""NERO 的控制值和现场配置。角度限位单位为度。"""

from enum import IntEnum
from typing import get_args

from vla_datacenter.configs import SDKProfile

FIRMWARE = get_args(SDKProfile)
JOINT_GROUPS = ("joint_12", "joint_34", "joint_56", "joint_7")
MAX_AGE_S = 0.15
# 现场实测范围，J6 正向上限为 50°。在线控制还应与 SDK 限位取交集。
LIMITS_DEG = (
    (-155, 155),
    (-100, 100),
    (-158, 158),
    (-58, 123),
    (-158, 158),
    (-42, 50),
    (-90, 90),
)
MARGIN_DEG = 2
WORK_LIMITS_DEG = tuple((lo + MARGIN_DEG, hi - MARGIN_DEG) for lo, hi in LIMITS_DEG)


class MotorPower(IntEnum):
    """0x471 的 enable_flag，joint_index=8 表示全部七轴。"""

    DISABLE = 0x01
    ENABLE = 0x02


class ControlMode(IntEnum):
    """上电初始化允许接管的控制来源。"""

    STANDBY = 0
    CAN_CTRL = 1
    ETHERNET_CONTROL_MODE = 3


class MotionStatus(IntEnum):
    REACHED = 0
    UNREACHED = 1
