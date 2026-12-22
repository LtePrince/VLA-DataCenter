from typing import Protocol, runtime_checkable

from vla_datacenter.drivers.base import DeviceDriver
from vla_datacenter.types.frames import CameraFrame


@runtime_checkable
class Camera(DeviceDriver, Protocol):
    """由使用者显式打开和关闭，支持单路视频及同步 RGB-D 帧组。"""

    def read(self, timeout_s: float) -> CameraFrame | None:
        """等待下一组帧。超时返回 None，设备故障抛出异常。"""
        ...
