"""HOME 配置读写流程，仅校验设备闲置条件，不触发运动。"""

from vla_datacenter.drivers.arm.control import observe_control_lock
from vla_datacenter.drivers.arm.home import (
    HomeAngles,
    HomeConflict,
    HomeSnapshot,
    edit_home,
    read_home,
    save_home,
)
from vla_datacenter.runtime.joints import CHANNELS


class HomeUnavailable(RuntimeError):
    """本机 HOME 文件不可用。"""


def _require_idle() -> None:
    for channel in CHANNELS.values():
        if observe_control_lock(channel)[0] is not False:
            raise HomeConflict(f"{channel} 控制锁被占用或状态未知")


def get_home() -> HomeSnapshot:
    try:
        return read_home()
    except (OSError, ValueError) as exc:
        raise HomeUnavailable("本机 HOME 文件不可读或内容无效") from exc


def apply_home(angles: HomeAngles, revision: str) -> HomeSnapshot:
    try:
        with edit_home():
            snapshot = get_home()
            if snapshot.revision != revision:
                raise HomeConflict("HOME 已变更，请刷新后重试")
            current = snapshot.current
            if (
                current.home_deg == angles.home_deg
                and current.via_deg == angles.via_deg
            ):
                return snapshot
            _require_idle()
            return save_home(angles, revision)
    except (OSError, ValueError) as exc:
        raise HomeUnavailable("保存 HOME 失败，请刷新并检查配置") from exc
