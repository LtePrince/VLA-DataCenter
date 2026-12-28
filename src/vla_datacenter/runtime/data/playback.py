"""从已保存的采样建立回放时间轴，只使用归档图像，不访问实时设备。"""

import json
import re
from collections.abc import Iterable

from vla_datacenter.inputs.cameras.gemini import depth_preview
from vla_datacenter.runtime.resources import Conflict
from vla_datacenter.types.data import Camera, Playback, PlaybackFrame
from vla_datacenter.utils.storage import Storage

_EXT = {"wrist": "jpg", "gemini": "jpg", "depth": "png"}
_STAMP = re.compile(r"[0-9]{1,19}")


def _stamp(images: dict, camera: Camera) -> str | None:
    image = images.get(camera)
    if not isinstance(image, dict):
        return None
    path = image.get("path")
    if not isinstance(path, str):
        return None
    prefix, suffix = f"{camera}/", f".{_EXT[camera]}"
    stamp = path.removeprefix(prefix).removesuffix(suffix)
    if not _STAMP.fullmatch(stamp) or path != prefix + stamp + suffix:
        return None
    return stamp


def timeline(key: str, lines: Iterable[bytes]) -> Playback:
    frames = []
    start = last = previous = None
    interval = 20_000_000  # 只有一行时按录制端默认的 50 Hz 展示一帧。
    for line in lines:
        try:
            row = json.loads(line)
        except (ValueError, RecursionError):
            # 中断录制可能只写入了最后一行的一部分。
            continue
        if not isinstance(row, dict):
            continue
        now, images = row.get("time_ns"), row.get("images")
        if type(now) is not int or not 0 <= now < 2**63 or not isinstance(images, dict):
            continue
        if last is not None and now <= last:
            continue
        stamps = (
            _stamp(images, "wrist"),
            _stamp(images, "gemini"),
            _stamp(images, "depth"),
        )
        if not any(stamps):
            continue
        if start is None:
            start = now
        if last is not None:
            interval = now - last
        last = now
        # 去掉相邻重复画面，仍保留所有采样贡献的时间跨度。
        if stamps != previous:
            frames.append(PlaybackFrame((now - start) / 1e6, *stamps))
            previous = stamps
    duration = (last - start + interval) / 1e6 if frames else 0
    return Playback(key, duration, frames)


def read_frame(storage: Storage, key: str, camera: Camera, stamp: str) -> bytes:
    if camera not in _EXT or not _STAMP.fullmatch(stamp):
        raise ValueError("镜头或帧时间戳无效")
    data = storage.read_bytes(key, camera, f"{stamp}.{_EXT[camera]}")
    if camera == "depth":
        try:
            from cv2 import error as ImageError
        except ImportError as exc:
            raise Conflict("未安装深度回放依赖") from exc
        try:
            return depth_preview(data)
        except (ImageError, ValueError, RuntimeError) as exc:
            raise Conflict("归档深度画面无法解码") from exc
    if not data.startswith(b"\xff\xd8"):
        raise Conflict("归档 JPEG 画面损坏")
    return data
