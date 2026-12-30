"""限定目录范围，提供本地数据读写和导出接口。"""

import json
import os
import shutil
import stat
from collections.abc import Callable, Generator, Iterator
from contextlib import closing, contextmanager
from pathlib import Path
from uuid import uuid4

from .archive import stream_archive
from .filesystem import _check_name, _directory_flags, _open_dir, _read_file, _walk


class Storage:
    """操作根目录的直接子目录，目录名和文件名均不接受路径。"""

    def __init__(self, root: Path):
        self.root = Path(os.path.abspath(root))

    @contextmanager
    def _root(self, *, nearest: bool = False) -> Iterator[int]:
        fd = os.open(self.root.anchor, _directory_flags())
        try:
            for part in self.root.parts[1:]:
                try:
                    child = _open_dir(part, fd)
                except FileNotFoundError:
                    if nearest:
                        break
                    raise
                os.close(fd)
                fd = child
            yield fd
        finally:
            os.close(fd)

    def list_directories(self) -> list[str]:
        try:
            with self._root() as root, os.scandir(root) as entries:
                return sorted(
                    e.name for e in entries if e.is_dir(follow_symlinks=False)
                )
        except FileNotFoundError:
            return []

    def disk_usage(self):
        """尚未创建根目录时，查询最近一级已存在父目录所在的文件系统。"""
        with self._root(nearest=True) as root:
            return shutil.disk_usage(root)

    @contextmanager
    def _directory(self, directory: str) -> Iterator[int]:
        _check_name(directory)
        with self._root() as root:
            fd = _open_dir(directory, root)
            try:
                yield fd
            finally:
                os.close(fd)

    @staticmethod
    def _json_at(fd: int, filename: str, info: os.stat_result) -> dict:
        with _read_file(fd, filename, info) as stream:
            data = json.load(stream)
        if not isinstance(data, dict):
            raise ValueError("JSON 顶层须为对象")
        return data

    def read_json(self, directory: str, filename: str) -> dict:
        _check_name(filename)
        with self._directory(directory) as fd:
            info = os.stat(filename, dir_fd=fd, follow_symlinks=False)
            return self._json_at(fd, filename, info)

    def update_json(
        self, directory: str, filename: str, update: Callable[[dict], None]
    ) -> None:
        """在同一目录内读改写，写入失败不替换原始对象。"""
        _check_name(filename)
        with self._directory(directory) as fd:
            info = os.stat(filename, dir_fd=fd, follow_symlinks=False)
            data = self._json_at(fd, filename, info)
            update(data)
            tmp = f".{uuid4().hex}.tmp"
            flags = os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW
            out = os.open(tmp, flags, 0o600, dir_fd=fd)
            try:
                with os.fdopen(out, "w", encoding="utf-8") as stream:
                    json.dump(
                        data, stream, ensure_ascii=False, indent=2, allow_nan=False
                    )
                    stream.flush()
                    os.fsync(stream.fileno())
                current = os.stat(filename, dir_fd=fd, follow_symlinks=False)
                if not os.path.samestat(info, current) or current.st_nlink != 1:
                    raise ValueError("待保存的文件已被替换")
                os.replace(tmp, filename, src_dir_fd=fd, dst_dir_fd=fd)
            except BaseException:
                os.unlink(tmp, dir_fd=fd)
                raise

    def lines(self, directory: str, filename: str) -> Generator[bytes]:
        _check_name(filename)
        with self._directory(directory) as fd:
            info = os.stat(filename, dir_fd=fd, follow_symlinks=False)
            with _read_file(fd, filename, info) as stream:
                yield from stream

    def read_bytes(self, directory: str, child: str, filename: str) -> bytes:
        _check_name(child)
        _check_name(filename)
        with self._directory(directory) as parent:
            fd = _open_dir(child, parent)
            try:
                info = os.stat(filename, dir_fd=fd, follow_symlinks=False)
                with _read_file(fd, filename, info) as stream:
                    return stream.read()
            finally:
                os.close(fd)

    def directory_size(self, directory: str) -> int:
        """递归检查目录，并统计所有普通文件的字节数。"""
        _check_name(directory)
        with self._root() as root:
            return sum(
                info.st_size
                for _, _, _, info in _walk(root, directory)
                if stat.S_ISREG(info.st_mode)
            )

    def validate_directory(self, directory: str) -> None:
        self.directory_size(directory)

    def archive(self, directories: list[str]) -> Generator[bytes]:
        """逐块输出 ZIP。调用者在发出响应头前校验目录，断连时关闭迭代器。"""
        if not directories:
            raise ValueError("未选择目录")
        for name in directories:
            _check_name(name)
        if len(set(directories)) != len(directories):
            raise ValueError("选择的目录重复")
        with self._root() as root:
            yield from stream_archive(root, directories)

    def remove_directory(self, directory: str) -> None:
        """删除已预检的目录。遍历时仍拒绝链接，按子项到父目录的顺序删除。"""
        _check_name(directory)
        with self._root() as root, closing(_walk(root, directory)) as items:
            for parent, name, _, info in items:
                if stat.S_ISDIR(info.st_mode):
                    os.rmdir(name, dir_fd=parent)
                else:
                    os.unlink(name, dir_fd=parent)
