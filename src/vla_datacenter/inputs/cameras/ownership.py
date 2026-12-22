"""按 Linux 设备节点和实际打开的文件描述符检查相机占用。"""

import os
import stat
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path

# USB 厂商、产品 ID 和型号标记。不同固件的产品 ID 可能不同。
_CAMERAS = {
    "wrist": ("2e1a", "0002", "insta360 x3"),
    "gemini": ("2bc5", "0670", "gemini"),
}


def _device_nodes(kind: str, sys: Path) -> set[str]:
    vendor, product, model = _CAMERAS[kind]
    nodes = set()
    devices = set()
    for usb in (sys / "bus/usb/devices").glob("*/idVendor"):
        try:
            if usb.read_text().strip().lower() != vendor:
                continue
            ident = (usb.parent / "idProduct").read_text().strip().lower()
            if (
                ident != product
                and model not in (usb.parent / "product").read_text().lower()
            ):
                continue
            bus = int((usb.parent / "busnum").read_text())
            dev = int((usb.parent / "devnum").read_text())
            devices.add(usb.parent.resolve())
            nodes.add(f"/dev/bus/usb/{bus:03}/{dev:03}")
        except FileNotFoundError:  # 拔出
            continue
    for video in (sys / "class/video4linux").glob("video*"):
        try:
            # 同一 USB 相机可暴露多路视频节点，节点名字可能被截短。
            interface = (video / "device").resolve(strict=True)
        except FileNotFoundError:
            continue
        if any(interface.is_relative_to(device) for device in devices):
            nodes.add(f"/dev/{video.name}")
    return nodes


def occupied_by(
    kind: str, proc: Path = Path("/proc"), sys: Path = Path("/sys")
) -> int | None:
    """只报告持有目标 USB 或视频节点的可见进程。"""
    nodes = _device_nodes(kind, sys)
    if not nodes:
        return None
    for pid in proc.iterdir():
        if not pid.name.isdecimal():
            continue
        try:
            for fd in (pid / "fd").iterdir():
                try:
                    if os.readlink(fd) in nodes:
                        return int(pid.name)
                except (FileNotFoundError, ProcessLookupError, PermissionError):
                    continue
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            # 进程可能已退出或不允许查看其描述符。最终能否打开由 SDK 判定。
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
