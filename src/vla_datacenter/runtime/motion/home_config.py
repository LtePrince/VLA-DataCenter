"""HOME 配置读写流程，仅校验设备闲置条件，不触发运动。"""

from vla_datacenter.runtime.resources import ResourceManager
from vla_datacenter.types.home import HomeAngles, HomeConflict, HomeSnapshot
from vla_datacenter.utils.storage.home import edit_home, read_home, save_home


class HomeUnavailable(RuntimeError):
    """本机 HOME 文件不可用。"""


def get_home() -> HomeSnapshot:
    try:
        return read_home()
    except (OSError, ValueError) as exc:
        raise HomeUnavailable("本机 HOME 文件不可读或内容无效") from exc


def apply_home(
    angles: HomeAngles, revision: str, *, resources: ResourceManager
) -> HomeSnapshot:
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
            resources.require_free()
            return save_home(angles, revision)
    except (OSError, ValueError) as exc:
        raise HomeUnavailable("保存 HOME 失败，请刷新并检查配置") from exc
