"""相机接口和工厂。具体驱动由设备进程注册。"""

from vla_datacenter.types.frames import CameraFrame, StreamFrame

from .base import Camera
from .factory import CameraFactory

__all__ = ["Camera", "CameraFactory", "CameraFrame", "StreamFrame"]
