"""按块生成 ZIP，文件内容不在内存中完整拼接，也不产生临时归档。"""

import os
import stat
import time
from collections.abc import Generator, Iterator
from contextlib import closing
from zipfile import ZIP_STORED, ZipFile, ZipInfo

from .filesystem import _read_file, _walk

_CHUNK = 256 * 1024


class _ZipOutput:
    """ZipFile 的不可回退输出，每批写入后由下载端取走字节。"""

    def __init__(self):
        self.buffer = bytearray()

    def write(self, data: bytes) -> int:
        self.buffer.extend(data)
        return len(data)

    def flush(self) -> None:
        pass

    def drain(self) -> Iterator[bytes]:
        block, self.buffer = memoryview(self.buffer), bytearray()
        for start in range(0, len(block), _CHUNK):
            yield bytes(block[start : start + _CHUNK])


def _entry(path: str, info: os.stat_result) -> ZipInfo:
    stamp = time.localtime(info.st_mtime)[:6]
    entry = ZipInfo(path, stamp) if 1980 <= stamp[0] <= 2107 else ZipInfo(path)
    # 预先告知文件大小，使 zipfile 可以在写入文件头时决定是否使用 ZIP64。
    entry.file_size = info.st_size
    return entry


def stream_archive(root: int, directories: list[str]) -> Generator[bytes]:
    """输入目录由调用方检查。仅保留 ZIP 目录索引和当前传输的文件块。"""
    output = _ZipOutput()
    with ZipFile(output, "w", ZIP_STORED, allowZip64=True) as z:
        for name in directories:
            with closing(_walk(root, name)) as items:
                for parent, filename, path, info in items:
                    if stat.S_ISDIR(info.st_mode):
                        z.mkdir(path)
                    else:
                        with (
                            _read_file(parent, filename, info) as src,
                            z.open(_entry(path, info), "w") as dst,
                        ):
                            while chunk := src.read(_CHUNK):
                                dst.write(chunk)
                                if len(output.buffer) >= _CHUNK:
                                    yield from output.drain()
                    if len(output.buffer) >= _CHUNK:
                        yield from output.drain()
    yield from output.drain()
