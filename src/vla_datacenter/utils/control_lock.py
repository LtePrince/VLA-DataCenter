"""与 UMI stellar/oversea/hw_lock.py 共用同一个 Linux CAN 通道锁。"""

import json
import os
import socket
import stat
import time
from collections.abc import Iterator
from contextlib import ExitStack, contextmanager
from dataclasses import dataclass, field
from io import FileIO
from pathlib import Path

from vla_datacenter.configs import validate_channel


class ArmBusy(RuntimeError):
    """已有协作进程占用当前通道。"""


def _lock_path(channel: str) -> Path:
    validate_channel(channel)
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


@dataclass(frozen=True, slots=True)
class ControlLease:
    """持有的文件描述符和控制通道，生命周期由 control_lock 管理。"""

    channel: str
    descriptor: int
    _path: str = field(repr=False)
    _directory: str | None = field(repr=False)
    _original: os.stat_result = field(repr=False)
    _fdinfo: FileIO = field(repr=False)
    _pid: int = field(repr=False)
    _lock_line: bytes = field(repr=False)

    def verify(self) -> None:
        # 每轴都重新查询内核。只复用 fdinfo 句柄，不能缓存持锁结果。
        if (
            os.getpid() != self._pid
            or os.environ.get("STELLAR_LOCK_DIR") != self._directory
        ):
            raise ArmBusy(f"{self.channel} 已失去控制锁")
        try:
            owned = os.fstat(self.descriptor)
            current = os.lstat(self._path)
            # 关闭的 FileIO 不再提供 fileno，即使新租约重用了两个 FD 编号。
            data = os.pread(self._fdinfo.fileno(), 4096, 0)
        except (OSError, ValueError) as exc:
            raise ArmBusy(f"{self.channel} 无法验证控制锁") from exc
        if (
            not os.path.samestat(owned, self._original)
            or not os.path.samestat(owned, current)
            or owned.st_nlink != 1
            or self._lock_line not in data
        ):
            raise ArmBusy(f"{self.channel} 已失去控制锁")


def _lock_line(fdinfo: FileIO, pid: int, channel: str) -> bytes:
    # 保留内核当前的字段间距，后续逐次匹配完整的独占锁记录（含 PID 和 inode）。
    wanted = [b"FLOCK", b"ADVISORY", b"WRITE", str(pid).encode()]
    for row in os.pread(fdinfo.fileno(), 4096, 0).splitlines(keepends=True):
        if (
            row.startswith(b"lock:")
            and row.endswith(b"\n")
            and row.split()[2:6] == wanted
        ):
            return row
    raise ArmBusy(f"{channel} 已失去控制锁")


@contextmanager
def control_lock(channel: str) -> Iterator[ControlLease]:
    """只取得协作锁，不连接设备，不抢占其他进程，不删除锁文件。"""
    directory = os.environ.get("STELLAR_LOCK_DIR")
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
        try:
            fdinfo = FileIO(f"/proc/self/fdinfo/{fd}", "r")
        except OSError as exc:
            raise ArmBusy(f"{channel} 无法验证控制锁") from exc
        with fdinfo:
            pid = os.getpid()
            try:
                line = _lock_line(fdinfo, pid, channel)
            except OSError as exc:
                raise ArmBusy(f"{channel} 无法验证控制锁") from exc
            yield ControlLease(
                channel, fd, str(path), directory, info, fdinfo, pid, line
            )
    finally:
        os.close(fd)


@contextmanager
def control_session(*channels: str) -> Iterator[tuple[ControlLease, ...]]:
    """按固定顺序取得全部通道，在接管前检查一次冲突，退出时一起释放。"""
    if not channels or len(set(channels)) != len(channels):
        raise ValueError("控制通道不能为空或重复")
    with ExitStack() as stack:
        leases = tuple(
            stack.enter_context(control_lock(channel)) for channel in sorted(channels)
        )
        check_old_controllers()
        for lease in leases:
            lease.verify()
        yield leases


# 只匹配有运动控制能力的旧程序，避免误把浏览、数据转换或采集页服务认作控制者。
_CONTROLLERS = {
    "zerog.py",
    "bringup_hold.py",
    "arm_bringup.py",
    "nero_position_validation.py",
    "nero_safe.py",
    "home_arms.py",
    "home_grav.py",
    "move_to_home_from.py",
    "follower_mit.py",
    "leader_sender_thor2.py",
    "teleop_receiver.py",
    "pedal_teleop_receiver.py",
    "web_jog.py",
    "gripper_master.py",
    "gripper_follower.py",
    "teleop.py",
}
_PROC = Path("/proc")


def check_old_controllers() -> None:
    """未使用协作锁的旧程序只能额外排查，不主动停进程或接管。"""
    try:
        for entry in _PROC.iterdir():
            if not entry.name.isdigit() or int(entry.name) == os.getpid():
                continue
            try:
                command = (entry / "comm").read_bytes().strip()
                if (
                    not command.startswith(b"python")
                    and os.fsdecode(command) not in _CONTROLLERS
                ):
                    continue
                args = (entry / "cmdline").read_bytes().split(b"\0")
            except (FileNotFoundError, ProcessLookupError):
                continue
            for idx, arg in enumerate(args):
                if arg in (b"-c", b"-"):
                    break
                name = os.path.basename(os.fsdecode(arg))
                if idx and args[idx - 1] == b"-m":
                    name = name.rsplit(".", 1)[-1] + ".py"
                if name in _CONTROLLERS:
                    raise ArmBusy(f"旧控制程序 {name} 正在运行（PID {entry.name}）")
                if name.endswith(".py"):
                    break
    except OSError as exc:
        raise ArmBusy("无法检查旧控制进程") from exc
