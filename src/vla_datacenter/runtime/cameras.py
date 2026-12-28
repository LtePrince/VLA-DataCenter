"""独立相机工作线程提供不可变帧快照，预览和录像不会重复打开相机。"""

import threading
import time
from collections.abc import Iterator

from vla_datacenter.inputs.cameras import CameraFactory, CameraFrame, StreamFrame
from vla_datacenter.inputs.cameras.gemini import GeminiCamera, depth_preview
from vla_datacenter.inputs.cameras.ownership import camera_lease
from vla_datacenter.inputs.cameras.x3 import X3Camera
from vla_datacenter.runtime.devices import open_devices
from vla_datacenter.runtime.resources import ResourceManager

_NAMES = {"wrist": "X3", "gemini": "Gemini"}
CAMERA_SOURCE = {
    "wrist": "wrist",
    "wrist-full": "wrist",
    "gemini": "gemini",
    "depth": "gemini",
}
_MAX_AGE_S = 2.0


def camera_stream(frame: CameraFrame, camera: str) -> StreamFrame:
    if camera == "wrist-full":
        if frame.full_view is None:
            raise RuntimeError("腕部完整鱼眼画面未就绪")
        return frame.full_view
    for stream in frame.streams:
        if stream.name == camera:
            return stream
    raise RuntimeError("相机画面不完整")


def camera_factory() -> CameraFactory:
    factory = CameraFactory()
    factory.register("wrist", X3Camera)
    factory.register("gemini", GeminiCamera)
    return factory


class CameraHub:
    def __init__(self, factory: CameraFactory | None = None):
        self._factory = factory or camera_factory()
        self._lifecycle = threading.Lock()
        self._changed = threading.Condition()
        self._stop = threading.Event()
        self._workers: dict[str, threading.Thread] = {}
        self._latest: dict[str, CameraFrame] = {}
        self._errors: dict[str, str] = {}

    def start(self) -> None:
        """仅响应显式启动。两台设备独立启动，重试只影响未连接的相机。"""
        with self._lifecycle, self._changed:
            if self._stop.is_set() and self._workers:
                raise RuntimeError("正在释放相机")
            self._stop.clear()
            for kind in _NAMES:
                if kind in self._workers:
                    continue
                self._errors.pop(kind, None)
                worker = threading.Thread(
                    target=self._acquire,
                    args=(kind,),
                    daemon=True,
                    name=f"vla-camera-{kind}",
                )
                self._workers[kind] = worker
                worker.start()

    def _acquire(self, kind: str) -> None:
        error = None
        try:
            with camera_lease(kind):
                if self._stop.is_set():
                    return
                device = self._factory.create(kind)
                with open_devices(device):
                    deadline = time.monotonic() + 12
                    while not self._stop.is_set():
                        frame = device.read(0.2)
                        if frame is None:
                            if time.monotonic() > deadline:
                                raise RuntimeError("等待图像超时")
                            continue
                        deadline = time.monotonic() + _MAX_AGE_S
                        with self._changed:
                            if not self._stop.is_set():
                                self._latest[kind] = frame
                                self._changed.notify_all()
        except ImportError as exc:
            error = f"未安装相机依赖 {exc.name}"
        except Exception as exc:
            error = str(exc) or type(exc).__name__
        finally:
            with self._changed:
                self._workers.pop(kind, None)
                self._latest.pop(kind, None)
                if error and not self._stop.is_set():
                    self._errors[kind] = error
                self._changed.notify_all()

    def stop(self) -> None:
        with self._lifecycle:
            with self._changed:
                self._stop.set()
                self._latest.clear()
                self._errors.clear()
                workers = list(self._workers.values())
                self._changed.notify_all()
            deadline = time.monotonic() + 6
            for worker in workers:
                worker.join(timeout=max(0, deadline - time.monotonic()))
            if any(w.is_alive() for w in workers):
                raise RuntimeError("相机尚未完成释放")

    def frames(self) -> dict[str, CameraFrame]:
        with self._changed:
            now = time.time_ns()
            return {
                k: frame
                for k, frame in self._latest.items()
                if 0 <= now - frame.received_ns <= _MAX_AGE_S * 1e9
            }

    def status(self) -> dict:
        with self._changed:
            frames = self.frames()
            failures = [
                f"{_NAMES[k]} · {self._errors[k]}" for k in _NAMES if k in self._errors
            ]
            return {
                "enabled": True,
                "user_on": bool(self._workers) and not self._stop.is_set(),
                "wrist": "wrist" in frames,
                "gemini": "gemini" in frames,
                "error": "，".join(failures) or None,
            }

    def next_frame(self, camera: str) -> CameraFrame:
        """等待请求之后收到的新帧，忽略已经缓存或仍在解码的旧画面。"""
        kind = CAMERA_SOURCE[camera]
        after = time.time_ns()
        with self._changed:

            def available():
                if self._stop.is_set() or kind not in self._workers:
                    raise RuntimeError("相机预览已关闭")
                frame = self._latest.get(kind)
                if frame and after <= frame.received_ns <= time.time_ns():
                    return frame
                return None

            frame = self._changed.wait_for(available, timeout=1.0)
            if frame is None:
                raise RuntimeError("等待相机新画面超时")
            return frame

    def mjpeg(self, camera: str) -> Iterator[bytes]:
        """仅消费预览，不启动硬件。每个 HTTP 写者只取最新帧，不积压录像。"""
        kind = CAMERA_SOURCE.get(camera)
        if kind is None:
            raise ValueError("不支持的相机画面")
        last = None
        while True:
            with self._changed:
                ready = self._changed.wait_for(
                    lambda: (
                        self._stop.is_set()
                        or kind not in self._workers
                        or self._latest.get(kind) is not last
                    ),
                    timeout=_MAX_AGE_S,
                )
                frame = self.frames().get(kind)
                if not ready or frame is None:
                    return
            last = frame
            stream = camera_stream(frame, camera)
            jpg = depth_preview(stream.data) if camera == "depth" else stream.data
            header = (
                b"--frame\r\nContent-Type: image/jpeg\r\n"
                + f"Content-Length: {len(jpg)}\r\n\r\n".encode()
            )
            yield header + jpg + b"\r\n"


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
