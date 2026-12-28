"""共享相机的控制与查询入口。"""

from collections.abc import Iterator

from vla_datacenter.runtime.resources import ResourceManager
from vla_datacenter.types.frames import CameraFrame

from .hub import CameraHub


class CameraManager:
    """预览与录制共用一个采集源，等待相机退出时不持有任务状态锁。"""

    def __init__(self, resources: ResourceManager, hub: CameraHub | None = None):
        self._resources = resources
        self._hub = hub if hub is not None else CameraHub()

    def set_preview(self, enabled: bool, *, session: str | None = None) -> None:
        with self._resources.command():
            with self._resources.lock:
                self._resources.check_session(session)
                self._resources.require_shareable()
            if enabled:
                self._hub.start()
            else:
                self._hub.stop()

    def frames(self) -> dict[str, CameraFrame]:
        return self._hub.frames()

    def status(self) -> dict:
        return self._hub.status()

    def next_frame(self, camera: str) -> CameraFrame:
        return self._hub.next_frame(camera)

    def mjpeg(self, camera: str) -> Iterator[bytes]:
        return self._hub.mjpeg(camera)

    def close(self) -> None:
        self._hub.stop()
