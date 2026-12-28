"""影子线程只入队快照。单写线程按顺序归档帧和双臂反馈。"""

import json
import os
import shutil
import time
from collections.abc import Callable
from datetime import UTC, datetime
from pathlib import Path
from queue import Empty, Full, Queue
from threading import Event, RLock, Thread
from uuid import uuid4

from vla_datacenter.configs import Side
from vla_datacenter.configs.data import recordings_dir
from vla_datacenter.drivers.arm import ArmSample
from vla_datacenter.types.data import ProductTag
from vla_datacenter.types.frames import CameraFrame

_FORMATS = {"wrist": "jpeg", "gemini": "jpeg", "depth": "png"}
_RESERVE = 1024**3


def validate_frames(frames: dict[str, CameraFrame], now: int):
    for key, names in (("wrist", {"wrist"}), ("gemini", {"gemini", "depth"})):
        group = frames.get(key)
        if not group or {s.name for s in group.streams} != names:
            raise RuntimeError("三路相机画面不完整")
        if not 0 <= now - group.received_ns <= 500_000_000:
            raise RuntimeError("相机画面已过期")
        for stream in group.streams:
            if stream.encoding != _FORMATS[stream.name] or not stream.data:
                raise RuntimeError("相机画面编码异常")


def _space(path: Path):
    if shutil.disk_usage(path).free < _RESERVE:
        raise RuntimeError("采集磁盘剩余空间不足 1 GiB")


class Recording:
    def __init__(
        self, home: dict, done: Callable, *, product: ProductTag | None = None
    ):
        self.started = time.monotonic()
        self.id = datetime.now(UTC).strftime("%Y%m%dT%H%M%SZ-") + uuid4().hex[:10]
        self.path = recordings_dir() / self.id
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
        self._queue = Queue(maxsize=50)
        self.count = 0
        self.error = None
        self._done = done

    @property
    def closing(self):
        return self._closing.is_set()

    def _manifest(self, status):
        tmp = self.path / ".manifest.tmp"
        tmp.write_text(
            json.dumps(
                {
                    **self.meta,
                    "status": status,
                    "samples": self.count,
                    "error": self.error,
                    "ended_ns": time.time_ns() if status != "recording" else None,
                },
                ensure_ascii=False,
                indent=2,
            ),
            encoding="utf-8",
        )
        tmp.replace(self.path / "manifest.json")

    def start(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        _space(self.path.parent)
        self.path.mkdir(mode=0o700)
        for camera in _FORMATS:
            (self.path / camera).mkdir()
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
                self._queue.put_nowait((now, arms, frames, gripper))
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

    def _write(self):
        last = {}
        with (self.path / "samples.jsonl").open("x", encoding="utf-8") as file:
            while not self.closing or not self._queue.empty():
                try:
                    now, arms, frames, gripper = self._queue.get(timeout=0.05)
                except Empty:
                    continue
                if self.count % 50 == 0:
                    _space(self.path)
                images = {}
                for group in frames.values():
                    for stream in group.streams:
                        name = stream.name
                        stamp = group.received_ns
                        ext = "jpg" if stream.encoding == "jpeg" else "png"
                        rel = f"{name}/{stamp}.{ext}"
                        if last.get(name) != stamp:
                            with (self.path / rel).open("xb") as image:
                                image.write(stream.data)
                            last[name] = stamp
                        images[name] = {
                            "path": rel,
                            "received_ns": stamp,
                            "device_ns": stream.device_ns,
                        }
                row = {
                    "time_ns": now,
                    "joints": {side: arm.angles for side, arm in arms.items()},
                    # SDK 原始 Unix 秒。关节反馈依次对应 J1/2、J3/4、J5/6、J7。
                    "arm_timestamps": {
                        side: {
                            "status_time": arm.status_time,
                            "angle_times": arm.angle_times,
                        }
                        for side, arm in arms.items()
                    },
                    "images": images,
                    "gripper": gripper,
                }
                file.write(json.dumps(row, allow_nan=False) + "\n")
                self.count += 1
                if self.count % 50 == 0:
                    file.flush()
            file.flush()
            os.fsync(file.fileno())

    def _run(self):
        try:
            try:
                self._write()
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
