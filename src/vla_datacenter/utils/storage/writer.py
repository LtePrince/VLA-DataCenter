"""将一个采集会话中的清单、图像和 JSONL 逐次写入新目录。"""

import json
import os
import shutil
from collections.abc import Iterable
from pathlib import Path

from .filesystem import _check_name

_RESERVE = 1024**3
_FLUSH_EVERY = 50

# 每个样本包含 JSON 记录和本次新增的二进制文件，文件由子目录名和文件名定位。
type SampleEntry = tuple[dict, dict[tuple[str, str], bytes]]


def _space(path: Path) -> None:
    if shutil.disk_usage(path).free < _RESERVE:
        raise RuntimeError("采集磁盘剩余空间不足 1 GiB")


class StorageWriter:
    def __init__(self, root: Path, session: str):
        _check_name(session)
        self.path = root / session
        self.count = 0

    def create(self, directories: Iterable[str]) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        _space(self.path.parent)
        self.path.mkdir(mode=0o700)
        for name in directories:
            _check_name(name)
            (self.path / name).mkdir()

    def write_manifest(self, manifest: dict) -> None:
        tmp = self.path / ".manifest.tmp"
        tmp.write_text(
            json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        tmp.replace(self.path / "manifest.json")

    def write_samples(self, samples: Iterable[SampleEntry]) -> None:
        """按顺序先存图像，再写引用这些文件的记录。正常结束时同步样本文件。"""
        with (self.path / "samples.jsonl").open("x", encoding="utf-8") as file:
            for row, images in samples:
                if self.count % _FLUSH_EVERY == 0:
                    _space(self.path)
                for (directory, name), data in images.items():
                    _check_name(directory)
                    _check_name(name)
                    with (self.path / directory / name).open("xb") as image:
                        image.write(data)
                file.write(json.dumps(row, allow_nan=False) + "\n")
                self.count += 1
                if self.count % _FLUSH_EVERY == 0:
                    file.flush()
            file.flush()
            os.fsync(file.fileno())
