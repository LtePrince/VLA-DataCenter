"""与 UMI stellar/oversea/hw_lock.py 共用同一个 Linux CAN 通道锁。"""

import json
import os
import re
import socket
import stat
import time
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path


class ArmBusy(RuntimeError):
    """已有协作进程占用当前通道。"""


def _lock_path(channel: str) -> Path:
    if not re.fullmatch(r"[a-zA-Z0-9_][a-zA-Z0-9_.-]{0,14}", channel):
        raise ValueError("无效的 CAN 接口名")
    directory = Path(os.environ.get("STELLAR_LOCK_DIR", "/tmp/stellar_locks"))
    return directory / f"{channel}.lock"


def observe_control_lock(channel: str) -> tuple[bool | None, int | None]:
    """通过 Linux 锁表观察协作锁。锁文件里可能保留上次持有者的信息。"""
    try:
        info = _lock_path(channel).lstat()
    except FileNotFoundError:
        return False, None
    except OSError:
        return None, None
    if not stat.S_ISREG(info.st_mode) or info.st_nlink != 1:
        return None, None
    major, minor = os.major(info.st_dev), os.minor(info.st_dev)
    identity = f"{major:02x}:{minor:02x}:{info.st_ino}"
    try:
        with Path("/proc/locks").open() as locks:
            for line in locks:
                fields = line.split()
                if len(fields) >= 6 and fields[1] == "FLOCK" and fields[5] == identity:
                    pid = int(fields[4])
                    return True, pid if pid > 0 else None
    except (OSError, ValueError):
        return None, None
    return False, None


@contextmanager
def control_lock(channel: str) -> Iterator[None]:
    """只取得协作锁，不连接设备，不抢占其他进程，不删除锁文件。"""
    path = _lock_path(channel)
    if not hasattr(os, "O_NOFOLLOW"):
        raise RuntimeError("机械臂控制需要 Linux SocketCAN")
    import fcntl

    path.parent.mkdir(mode=0o1777, parents=True, exist_ok=True)
    fd = os.open(path, os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW | os.O_NONBLOCK, 0o666)
    try:
        info = os.fstat(fd)
        if not stat.S_ISREG(info.st_mode) or info.st_nlink != 1:
            raise RuntimeError(f"控制权锁文件异常 {path}")
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            owner = os.pread(fd, 4096, 0).decode(errors="replace")
            raise ArmBusy(f"{channel} 控制权已被占用 {owner!r}") from exc
        owner = {
            "pid": os.getpid(),
            "who": "VLA-DataCenter NERO",
            "host": socket.gethostname(),
            "since": time.time(),
        }
        os.ftruncate(fd, 0)
        os.pwrite(fd, json.dumps(owner).encode(), 0)
        yield
    finally:
        os.close(fd)
