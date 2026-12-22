"""Linux 相机占用检查，只观察进程和文件描述符，不向其他进程发信号。"""

import os
import stat
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path

_PROGRAMS = {
    "wrist": {"x3_live", "wrist_cam_streamer.py", "vla-x3-capture"},
    "gemini": {"gemini_preview.py", "gemini_capture.py"},
}
_USB_VENDOR = {"wrist": "2e1a", "gemini": "2bc5"}


def _device_nodes(kind: str, sys: Path) -> set[str]:
    nodes = set()
    for usb in (sys / "bus/usb/devices").glob("*/idVendor"):
        try:
            if usb.read_text().strip() != _USB_VENDOR[kind]:
                continue
            bus = int((usb.parent / "busnum").read_text())
            dev = int((usb.parent / "devnum").read_text())
            nodes.add(f"/dev/bus/usb/{bus:03}/{dev:03}")
        except FileNotFoundError:  # 拔出
            continue
    for name in (sys / "class/video4linux").glob("video*/name"):
        try:
            product = name.read_text().lower()
        except FileNotFoundError:
            continue
        if ("orbbec" if kind == "gemini" else "insta360") in product:
            nodes.add(f"/dev/{name.parent.name}")
    return nodes


def occupied_by(
    kind: str, proc: Path = Path("/proc"), sys: Path = Path("/sys")
) -> int | None:
    """识别尚未打开设备的相机程序，以及持有同一 USB 或视频节点的进程。"""
    nodes = _device_nodes(kind, sys)
    names = _PROGRAMS[kind]
    for pid in proc.iterdir():
        if not pid.name.isdecimal():
            continue
        try:
            args = (pid / "cmdline").read_bytes().split(b"\0")
            if any(os.path.basename(os.fsdecode(a)) in names for a in args):
                return int(pid.name)
            if not nodes:
                continue
            for fd in (pid / "fd").iterdir():
                try:
                    if os.readlink(fd) in nodes:
                        return int(pid.name)
                except FileNotFoundError:
                    continue
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            # 系统服务即使属于当前用户也可能隐藏 fd，先匹配已知采集程序。
            continue
    return None


@contextmanager
def camera_lease(kind: str) -> Iterator[None]:
    import fcntl

    directory = Path(os.environ.get("VLA_CAMERA_LOCK_DIR", "/tmp/vla-cameras"))
    directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    fd = os.open(
        directory / f"{kind}.lock",
        os.O_CREAT | os.O_NOFOLLOW | os.O_NONBLOCK | os.O_RDWR,
        0o600,
    )
    try:
        if not stat.S_ISREG(os.fstat(fd).st_mode):
            raise RuntimeError("相机锁异常")
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError("相机已由另一采集实例使用") from exc
        if owner := occupied_by(kind):
            raise RuntimeError(f"相机已被 PID {owner} 占用")
        yield
    finally:
        os.close(fd)
