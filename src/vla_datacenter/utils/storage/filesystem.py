"""基于目录描述符遍历。每次打开时拒绝符号链接，避免检查后路径被替换。"""

import errno
import os
import stat
from collections.abc import Generator
from contextlib import contextmanager


def _directory_flags() -> int:
    # 延迟求值，离线标定演示不打开 Linux 录像库。实际访问仍要求全部保护位。
    return os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW


def _check_name(name: str) -> None:
    if (
        not isinstance(name, str)
        or name in ("", ".", "..")
        or any(char in name for char in "/\\:\0")
    ):
        raise ValueError("需要单个目录名或文件名")


def _open_dir(name: str, parent: int) -> int:
    try:
        return os.open(name, _directory_flags(), dir_fd=parent)
    except OSError as exc:
        if exc.errno in (errno.ELOOP, errno.ENOTDIR):
            raise ValueError("目录无效或包含符号链接") from exc
        raise


def _check_file(info: os.stat_result) -> None:
    if not stat.S_ISREG(info.st_mode) or info.st_nlink != 1:
        raise ValueError("只允许普通文件，不支持链接或特殊文件")


@contextmanager
def _read_file(parent: int, name: str, info: os.stat_result):
    _check_file(info)
    try:
        fd = os.open(name, os.O_RDONLY | os.O_NONBLOCK | os.O_NOFOLLOW, dir_fd=parent)
    except OSError as exc:
        if exc.errno == errno.ELOOP:
            raise ValueError("文件被替换为符号链接") from exc
        raise
    with os.fdopen(fd, "rb") as stream:
        actual = os.fstat(fd)
        _check_file(actual)
        if not os.path.samestat(info, actual):
            raise ValueError("文件已被替换")
        yield stream


def _walk(
    parent: int, name: str, prefix: str = ""
) -> Generator[tuple[int, str, str, os.stat_result]]:
    """后序遍历，保留空目录。父目录描述符只在当前迭代期间有效。"""
    _check_name(name)
    path = prefix + name + "/"
    fd = _open_dir(name, parent)
    try:
        with os.scandir(fd) as entries:
            for entry in entries:
                info = entry.stat(follow_symlinks=False)
                if stat.S_ISDIR(info.st_mode):
                    yield from _walk(fd, entry.name, path)
                else:
                    _check_name(entry.name)
                    _check_file(info)
                    yield fd, entry.name, path + entry.name, info
        yield parent, name, path, os.fstat(fd)
    finally:
        os.close(fd)
