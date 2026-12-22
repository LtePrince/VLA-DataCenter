from collections.abc import Callable

from .base import Camera


class CameraFactory:
    """按类型创建相机。每个工厂独立注册，驱动参数可用 partial 绑定。"""

    def __init__(self) -> None:
        self._builders: dict[str, Callable[[], Camera]] = {}

    def register(self, kind: str, builder: Callable[[], Camera]) -> None:
        """注册构造器，构造器仅在 create 时调用。"""
        if not kind.strip() or kind != kind.strip():
            raise ValueError("相机类型不能为空或带首尾空格")
        if kind in self._builders:
            raise ValueError(f"相机类型已注册 {kind!r}")
        self._builders[kind] = builder

    def create(self, kind: str) -> Camera:
        """创建未打开的相机实例，连接由 open_devices 或调用方管理。"""
        builder = self._builders.get(kind)
        if builder is None:
            raise ValueError(f"未注册的相机类型 {kind!r}")
        camera = builder()
        if not isinstance(camera, Camera):
            raise TypeError(f"{kind!r} 构造器未返回 Camera 实例")
        return camera
