"""限定目录范围，提供本地数据读写和导出接口。"""

import json
import os
import shutil
import stat
from collections.abc import Generator, Iterator
from contextlib import closing, contextmanager
from pathlib import Path

from .archive import stream_archive
from .filesystem import _DIRECTORY, _check_name, _open_dir, _read_file, _walk


class Storage:
    """操作根目录的直接子目录，目录名和文件名均不接受路径。"""

    def __init__(self, root: Path):
        self.root = Path(os.path.abspath(root))

    @contextmanager
    def _root(self, *, nearest: bool = False) -> Iterator[int]:
        fd = os.open(self.root.anchor, _DIRECTORY)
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

    def read_json(self, directory: str, filename: str) -> dict:
        _check_name(directory)
        _check_name(filename)
        with self._root() as root:
            fd = _open_dir(directory, root)
            try:
                info = os.stat(filename, dir_fd=fd, follow_symlinks=False)
                with _read_file(fd, filename, info) as stream:
                    data = json.load(stream)
            finally:
                os.close(fd)
        if not isinstance(data, dict):
            raise ValueError("JSON 顶层须为对象")
        return data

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
