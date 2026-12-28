"""影子线程只入队快照。单写线程按顺序归档帧和双臂反馈。"""

import time
from collections.abc import Callable, Iterator
from datetime import UTC, datetime
from queue import Empty, Full, Queue
from threading import Event, RLock, Thread
from uuid import uuid4

from vla_datacenter.configs import Side
from vla_datacenter.configs.data import recordings_dir
from vla_datacenter.drivers.arm import ArmSample
from vla_datacenter.types.data import ProductTag
from vla_datacenter.types.frames import CameraFrame
from vla_datacenter.utils.storage import StorageWriter
from vla_datacenter.utils.storage.writer import SampleEntry

from .sampling import FORMATS, Sample, validate_frames


class Recording:
    def __init__(
        self, home: dict, done: Callable, *, product: ProductTag | None = None
    ):
        self.started = time.monotonic()
        self.id = datetime.now(UTC).strftime("%Y%m%dT%H%M%SZ-") + uuid4().hex[:10]
        self._storage = StorageWriter(recordings_dir(), self.id)
        self.path = self._storage.path
        self.meta = {
            "format": 1,
            "session": self.id,
            "started_ns": time.time_ns(),
            "home": home,
            "units": {"joints": "rad", "depth": "mm"},
            "master": "right",
            "follower": "left",
            "target_hz": 50,
        }
        if product is not None:
            self.meta["product"] = product.model_dump()
        self._closing = Event()
        self._submit_lock = RLock()
        self._writer = Thread(target=self._run, name="vla-writer", daemon=True)
        self._queue: Queue[Sample] = Queue(maxsize=50)
        self.error = None
        self._done = done

    @property
    def count(self) -> int:
        return self._storage.count

    @property
    def closing(self) -> bool:
        return self._closing.is_set()

    def _manifest(self, status: str) -> None:
        self._storage.write_manifest(
            {
                **self.meta,
                "status": status,
                "samples": self.count,
                "error": self.error,
                "ended_ns": time.time_ns() if status != "recording" else None,
            }
        )

    def start(self) -> None:
        self._storage.create(FORMATS)
        self._manifest("recording")
        self._writer.start()

    def submit(
        self,
        arms: dict[Side, ArmSample],
        frames: dict[str, CameraFrame],
        gripper: dict | None,
    ):
        with self._submit_lock:
            if self.closing:
                return
            now = time.time_ns()
            try:
                validate_frames(frames, now)
                self._queue.put_nowait(Sample(now, arms, frames, gripper))
            except Full:
                self.stop("磁盘写入跟不上采样，采集已中断")
            except RuntimeError as exc:
                self.stop(str(exc))

    def stop(self, reason: str | None = None):
        with self._submit_lock:
            if reason and not self.closing:
                self.error = reason
            self._closing.set()

    def join(self):
        self._writer.join()

    def _samples(self) -> Iterator[SampleEntry]:
        last = {}
        while not self.closing or not self._queue.empty():
            try:
                sample = self._queue.get(timeout=0.05)
            except Empty:
                continue
            yield sample.encode(last)

    def _run(self):
        try:
            try:
                self._storage.write_samples(self._samples())
                if not self.count and not self.error:
                    self.error = "没有采集到有效样本"
            except Exception:
                self.error = "采集写入失败，请检查磁盘"
            self._closing.set()
            self._manifest("incomplete" if self.error else "complete")
        except OSError:
            self.error = "无法保存采集清单，请检查磁盘"
        finally:
            self._done(self)
