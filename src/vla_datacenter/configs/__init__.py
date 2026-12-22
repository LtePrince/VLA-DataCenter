"""设备配置。读取和校验配置不加载硬件 SDK。"""

from .arms import (
    ArmConfig,
    SDKProfile,
    Side,
    get_arms,
    load_arms,
    sdk_profile_for,
    validate_channel,
)

__all__ = [
    "ArmConfig",
    "SDKProfile",
    "Side",
    "get_arms",
    "load_arms",
    "sdk_profile_for",
    "validate_channel",
]
