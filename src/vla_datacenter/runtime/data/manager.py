"""按会话协调查询、商品编辑、回放、下载和删除，磁盘操作交给 Storage。"""

import re
from collections import Counter
from collections.abc import Callable, Iterator
from contextlib import closing, contextmanager
from threading import Lock

from vla_datacenter.runtime.data.playback import read_frame, timeline
from vla_datacenter.runtime.resources import Conflict
from vla_datacenter.types.data import (
    Camera,
    DiskUsage,
    Playback,
    ProductTag,
    RecordingInfo,
    RecordingList,
    RecordingManifest,
)
from vla_datacenter.utils.storage import ReplayFrame, Storage, read_left_trajectory

_SESSION = re.compile(r"[0-9]{8}T[0-9]{6}Z-[0-9a-f]{10}")


def _check_ids(ids: list[str]) -> None:
    if not ids or any(not _SESSION.fullmatch(key) for key in ids):
        raise ValueError("采集编号无效")
    if len(set(ids)) != len(ids):
        raise ValueError("采集编号重复")


def _saved_config(manifest: dict) -> dict | None:
    """只取本次采集生效的配置，不返回 HOME 历史版本。"""
    config = {}
    if "target_hz" in manifest:
        config["target_hz"] = manifest["target_hz"]
    units = manifest.get("units")
    if isinstance(units, dict):
        config["units"] = {k: units[k] for k in ("joints", "depth") if k in units}
    home = manifest.get("home")
    if isinstance(home, dict) and isinstance(current := home.get("current"), dict):
        fields = ("name", "label", "home_deg", "via_deg")
        config["home"] = {k: current[k] for k in fields if k in current}
    return config or None


class DataManager:
    def __init__(self, storage: Storage, collection_status: Callable[[], dict]):
        self._storage = storage
        self._collection_status = collection_status
        self._lock = Lock()
        self._downloads: Counter[str] = Counter()
        self._mutating: set[str] = set()
        self._replaying: set[str] = set()

    def disk_usage(self) -> DiskUsage:
        usage = self._storage.disk_usage()
        return DiskUsage(usage.total, usage.used, usage.free)

    def list_recordings(self) -> RecordingList:
        directories = self._storage.list_directories()
        active = self._collection_status()
        records = []
        for key in directories:
            if not _SESSION.fullmatch(key):
                continue
            try:
                records.append(self._info(key, active))
            except FileNotFoundError:
                # 目录可能在列出后被另一个请求删除。
                continue
        records.sort(key=lambda r: (r.started_ns or 0, r.session_id), reverse=True)
        return RecordingList(records, self.disk_usage())

    def get_recording(self, session_id: str) -> RecordingInfo:
        _check_ids([session_id])
        return self._info(session_id, self._collection_status(), detail=True)

    def _manifest(self, key: str) -> tuple[RecordingManifest, dict]:
        try:
            raw = self._storage.read_json(key, "manifest.json")
            meta = RecordingManifest.model_validate(raw)
        except (FileNotFoundError, ValueError) as exc:
            raise Conflict("采集清单缺失或损坏") from exc
        if meta.session != key:
            raise Conflict("采集编号与清单不一致")
        if meta.status != "recording" and (
            meta.ended_ns is None or meta.ended_ns < meta.started_ns
        ):
            raise Conflict("采集清单的结束时间无效")
        return meta, raw

    def _info(self, key: str, active: dict, *, detail: bool = False) -> RecordingInfo:
        with self._lock:
            downloading = key in self._downloads
            mutating = key in self._mutating
            replaying = key in self._replaying

        size = 0
        try:
            size = self._storage.directory_size(key)
            meta, raw = self._manifest(key)
        except FileNotFoundError:
            raise
        except (Conflict, OSError, ValueError) as exc:
            error = str(exc) if isinstance(exc, Conflict) else "采集目录不可读或含链接"
            return RecordingInfo(
                session_id=key,
                status="abnormal",
                started_ns=None,
                ended_ns=None,
                duration_s=None,
                samples=None,
                size_bytes=size,
                error=error,
                downloading=downloading,
                can_download=False,
                can_delete=False,
                can_edit_product=False,
                product=None,
            )

        status = meta.status
        error = meta.error
        ended = meta.ended_ns
        samples = meta.samples
        duration = (ended - meta.started_ns) / 1e9 if ended is not None else None
        if active["session"] == key:
            status = "saving" if active["closing"] else "recording"
            samples, duration, ended = active["ep"], active["ep_time"], None
        elif status == "recording":
            status = "abnormal"
            error = "录制未正常结束，清单未更新"
            samples = None

        available = status in ("complete", "incomplete") and not mutating
        return RecordingInfo(
            session_id=key,
            status=status,
            started_ns=meta.started_ns,
            ended_ns=ended,
            duration_s=duration,
            samples=samples,
            size_bytes=size,
            error=error,
            downloading=downloading,
            can_download=available,
            can_delete=available and not downloading and not replaying,
            can_edit_product=available and not downloading and not replaying,
            product=meta.product,
            config=_saved_config(raw) if detail else None,
        )

    def _check_playback(self, key: str) -> None:
        _check_ids([key])
        if self._collection_status()["session"] == key:
            raise Conflict("采集中或保存中的记录暂不可回放")
        meta, _ = self._manifest(key)
        if meta.status == "recording":
            raise Conflict("录制未正常结束，请先检查采集清单")

    def playback(self, session_id: str) -> Playback:
        self._check_playback(session_id)
        self._storage.validate_directory(session_id)
        with closing(self._storage.lines(session_id, "samples.jsonl")) as lines:
            return timeline(session_id, lines)

    def frame(self, session_id: str, camera: Camera, stamp: str) -> bytes:
        # 只核对会话清单和目标文件，不为单帧请求遍历整批目录。
        self._check_playback(session_id)
        return read_frame(self._storage, session_id, camera, stamp)

    @contextmanager
    def _reserve(self, ids: list[str], *, exclusive: bool) -> Iterator[None]:
        """整批占用后再做预检。只在更改占用时持锁，允许并行下载。"""
        _check_ids(ids)
        with self._lock:
            if self._mutating.intersection(ids):
                raise Conflict("所选采集记录正在编辑或删除")
            if exclusive:
                if self._replaying.intersection(ids):
                    raise Conflict("正在回放左臂，不能编辑或删除这条记录")
                if any(key in self._downloads for key in ids):
                    raise Conflict("所选采集记录正在下载，不能编辑或删除")
                self._mutating.update(ids)
            else:
                self._downloads.update(ids)
        try:
            active = self._collection_status()["session"]
            if active in ids:
                raise Conflict("采集中或保存中的记录暂不可操作")
            for key in ids:
                try:
                    self._storage.validate_directory(key)
                except ValueError as exc:
                    raise Conflict("采集目录包含链接或无效文件") from exc
                meta, _ = self._manifest(key)
                if meta.status == "recording":
                    raise Conflict("录制未正常结束，请先检查采集清单")
            yield
        finally:
            with self._lock:
                if exclusive:
                    self._mutating.difference_update(ids)
                else:
                    for key in ids:
                        self._downloads[key] -= 1
                        if not self._downloads[key]:
                            del self._downloads[key]

    @contextmanager
    def load_trajectory(self, session_id: str) -> Iterator[tuple[ReplayFrame, ...]]:
        """只读占用至运动结束。允许同时查看视频或下载，不允许删除或改写清单。"""
        _check_ids([session_id])
        with self._lock:
            if session_id in self._mutating or session_id in self._replaying:
                raise Conflict("采集记录正在编辑、删除或回放")
            self._replaying.add(session_id)
        try:
            if self._collection_status()["session"] == session_id:
                raise Conflict("采集中或保存中的记录暂不可回放")
            self._storage.validate_directory(session_id)
            yield read_left_trajectory(self._storage, session_id)
        finally:
            with self._lock:
                self._replaying.remove(session_id)

    @contextmanager
    def download(self, session_ids: list[str]) -> Iterator[Iterator[bytes]]:
        ids = list(session_ids)
        with (
            self._reserve(ids, exclusive=False),
            closing(self._storage.archive(ids)) as stream,
        ):
            yield stream

    def delete(self, session_ids: list[str], *, confirmed: bool) -> list[str]:
        if confirmed is not True:
            raise Conflict("需要明确确认永久删除")
        ids = list(session_ids)
        with self._reserve(ids, exclusive=True):
            for key in ids:
                self._storage.remove_directory(key)
        return ids

    def set_product(self, session_id: str, product: ProductTag | None) -> RecordingInfo:
        def edit(raw: dict) -> None:
            if product is None:
                raw.pop("product", None)
            else:
                raw["product"] = product.model_dump()

        with self._reserve([session_id], exclusive=True):
            self._storage.update_json(session_id, "manifest.json", edit)
        return self.get_recording(session_id)
