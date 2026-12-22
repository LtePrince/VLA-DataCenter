"""左右臂各自的 CAN 通道和固件版本。"""

import os
import re
import sysconfig
import tomllib
from collections.abc import Mapping
from dataclasses import dataclass, field
from functools import cache
from pathlib import Path
from types import MappingProxyType
from typing import Literal, get_args

Side = Literal["left", "right"]
SDKProfile = Literal["v111", "v112"]


def validate_channel(channel: str) -> None:
    if not isinstance(channel, str) or not re.fullmatch(
        r"[a-zA-Z0-9_][a-zA-Z0-9_.-]{0,14}", channel
    ):
        raise ValueError("无效的 CAN 接口名")


def sdk_profile_for(version: str) -> SDKProfile:
    """按 pyAgxArm 的 NeroFW 兼容范围选择驱动，版本号按整数段比较。"""
    if not isinstance(version, str) or not re.fullmatch(
        r"[1-9][0-9]{0,2}\.([0-9]{2}|[1-9][0-9]{2})", version
    ):
        raise ValueError(f"固件版本格式错误 {version!r}，应为字符串，如 1.23")
    major, minor = map(int, version.split("."))
    if max(major, minor) > 255:
        raise ValueError(f"固件版本超出 SDK 字段范围 {version}")
    if (major, minor) == (1, 11):
        return "v111"
    if (major, minor) >= (1, 12):
        return "v112"
    raise ValueError(f"不支持固件 {version}，需要 NERO 1.11 或以上版本")


@dataclass(frozen=True, slots=True)
class ArmConfig:
    channel: str
    firmware_version: str
    sdk_profile: SDKProfile = field(init=False)

    def __post_init__(self):
        validate_channel(self.channel)
        object.__setattr__(self, "sdk_profile", sdk_profile_for(self.firmware_version))


def load_arms(directory: Path) -> Mapping[Side, ArmConfig]:
    arms = {}
    for side in get_args(Side):
        path = directory / f"{side}_arm.toml"
        try:
            data = tomllib.loads(path.read_text(encoding="utf-8"))
            if data.keys() != {"channel", "firmware_version"}:
                raise ValueError("配置必须且只能包含 channel 和 firmware_version")
            arms[side] = ArmConfig(**data)
        except (OSError, ValueError) as exc:
            raise ValueError(f"无法加载机械臂配置 {path}，{exc}") from exc
    if arms["left"].channel == arms["right"].channel:
        raise ValueError("左右臂不能共用同一 CAN 通道")
    return MappingProxyType(arms)


@cache
def get_arms() -> Mapping[Side, ArmConfig]:
    """单进程使用同一份配置，避免已持锁的通道在运动过程中改变。"""
    if directory := os.environ.get("VLA_CONFIG_DIR"):
        return load_arms(Path(directory).expanduser())
    root = Path(__file__).resolve().parents[3]
    if (root / "pyproject.toml").is_file():
        return load_arms(root / "configs")
    return load_arms(Path(sysconfig.get_path("data")) / "share/vla-datacenter/configs")
