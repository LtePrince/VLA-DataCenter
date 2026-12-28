"""录制会话管理。运动线程按需提供快照，文件由 Recording 的写线程归档。"""

import time
from collections.abc import Callable

from vla_datacenter.drivers.arm.home import HomeSnapshot
from vla_datacenter.runtime.arm import ArmManager
from vla_datacenter.runtime.camera import CameraManager
from vla_datacenter.runtime.resources import Conflict, ResourceManager
from vla_datacenter.types.data import ProductTag

from .recording import Recording
from .sampling import validate_frames
from .snapshot import SnapshotCamera, capture_snapshot


class CollectionManager:
    def __init__(
        self,
        resources: ResourceManager,
        arms: ArmManager,
        cameras: CameraManager,
        *,
        get_home: Callable[[], HomeSnapshot],
    ):
        self._resources = resources
        self._arms = arms
        self._cameras = cameras
        self._get_home = get_home
        self._record: Recording | None = None
        self._saved = 0
        self.error: str | None = None

    def snapshot(self, camera: SnapshotCamera) -> tuple[str, bytes]:
        return capture_snapshot(camera, self._cameras, self._arms)

    def start(
        self, *, session: str | None = None, product: ProductTag | None = None
    ) -> None:
        with self._resources.command(), self._resources.lock:
            self._resources.check_session(session)
            if not self._resources.following:
                raise Conflict("请先开启影子模式")
            self._arms.require_ready()
            validate_frames(self._cameras.frames(), time.time_ns())
            record = Recording(
                self._get_home().model_dump(mode="json"),
                self._finished,
                product=product,
            )
            self._resources.claim_recording(record.id)
            try:
                record.start()
            except BaseException:
                self._resources.release_recording(record.id)
                raise
            self.error = None
            self._record = record

    def stop(self, *, session: str | None, confirmed: bool) -> None:
        with self._resources.command(), self._resources.lock:
            if confirmed is not True:
                raise Conflict("需要现场明确确认")
            self._resources.check_session(session, stopping=True)
            if self._record is None or self._record.closing:
                raise Conflict("没有可停止的采集")
            self._record.stop()

    def _finished(self, record: Recording) -> None:
        with self._resources.lock:
            if record.error:
                self.error = record.error
            else:
                self._saved = record.count
            self._record = None
            self._resources.release_recording(record.id)

    def on_motion_started(self) -> None:
        self.error = None

    def on_sample(self, snapshot: Callable[[], dict], sample: dict | None) -> None:
        # 运动回路不等待请求锁。仅在录像期间复制双臂状态和读取帧。
        record = self._record
        if record is not None and not record.closing:
            record.submit(snapshot(), self._cameras.frames(), sample)

    def interrupt(self, reason: str) -> None:
        with self._resources.lock:
            if self._record is not None:
                self._record.stop(reason)

    def join(self) -> None:
        record = self._record
        if record is not None:
            record.join()

    def status(self) -> dict:
        with self._resources.lock:
            rec = self._record
            return {
                "session": rec.id if rec else None,
                "product": rec.meta.get("product") if rec else None,
                "ep": rec.count if rec else 0,
                "ep_saved": self._saved,
                "ep_time": round(time.monotonic() - rec.started, 2) if rec else None,
                "closing": bool(rec and rec.closing),
            }
