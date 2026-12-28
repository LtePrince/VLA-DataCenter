"""X3 SDK 专用采集子进程与双鱼眼解码。浏览器和录像共享右半工作区镜头。"""

import os
import socket
import struct
import subprocess
import sys
import time
from pathlib import Path

from vla_datacenter.types.frames import CameraFrame, StreamFrame

_HEADER = struct.Struct("=IBqq")
_CODECS = {1: "h264", 2: "hevc"}


def _wrist(image, host_ns: int, device_ms: int) -> CameraFrame:
    import cv2

    height, width = image.shape[:2]
    if width != height * 2:
        raise RuntimeError("X3 未输出左右双鱼眼画面")
    # 从同一帧取完整右镜头，缩略图与 UMI 录制仍取中央 75%。
    lens = image[:, height:]
    size = round(height * 0.75)
    start = (height - size) // 2
    crop = lens[start : start + size, start : start + size]

    def encode(name, pixels):
        ok, jpg = cv2.imencode(".jpg", pixels, [cv2.IMWRITE_JPEG_QUALITY, 92])
        if not ok:
            raise RuntimeError("X3 腕部画面编码失败")
        return StreamFrame(name, "jpeg", jpg.tobytes(), device_ms * 1_000_000)

    return CameraFrame(
        host_ns, (encode("wrist", crop),), full_view=encode("wrist-full", lens)
    )


class X3Camera:
    def __init__(self):
        self._proc = None
        self._link = None
        self._decoder = None
        self._buffer = bytearray()
        self._previous = None

    def open(self) -> None:
        import av  # noqa: F401  在打开设备前验证解码依赖

        default = Path(sys.prefix) / "bin" / "vla-x3-capture"
        binary = Path(os.getenv("VLA_X3_BRIDGE", str(default))).expanduser()
        if not binary.is_absolute() or not os.access(binary, os.X_OK):
            raise RuntimeError("未安装 vla-x3-capture，请先编译 X3 SDK 采集程序")
        link, peer = socket.socketpair()
        try:
            with peer:
                self._proc = subprocess.Popen(
                    [binary], stdin=peer, stdout=subprocess.DEVNULL
                )
        except BaseException:
            link.close()
            raise
        self._link = link

    def _receive(self, size: int, end: float) -> bool:
        while len(self._buffer) < size:
            delay = end - time.monotonic()
            if delay <= 0:
                return False
            self._link.settimeout(delay)
            try:
                data = self._link.recv(65536)
            except TimeoutError:
                return False
            if not data:
                raise RuntimeError("X3 采集程序已退出，请检查 USB 模式、权限和 SDK")
            self._buffer.extend(data)
        return True

    def read(self, timeout_s: float) -> CameraFrame | None:
        import av

        if self._link is None:
            raise RuntimeError("X3 尚未打开")
        end = time.monotonic() + timeout_s
        while self._receive(_HEADER.size, end):
            size, fmt, ms, host_ns = _HEADER.unpack_from(self._buffer)
            if fmt not in _CODECS or not 0 < size <= 8 * 1024 * 1024:
                raise RuntimeError("X3 采集数据包异常")
            stop = _HEADER.size + size
            if not self._receive(stop, end):
                return None
            payload = bytes(self._buffer[_HEADER.size : stop])
            del self._buffer[:stop]
            if self._decoder is None:
                self._decoder = av.CodecContext.create(_CODECS[fmt], "r")
                self._decoder.thread_count = 1
            # Annex B 解析器在遇到下一帧起始码时才交付上一帧。
            stamp = self._previous or (host_ns, ms)
            self._previous = (host_ns, ms)
            for packet in self._decoder.parse(payload):
                images = self._decoder.decode(packet)
                if images:
                    return _wrist(images[-1].to_ndarray(format="bgr24"), *stamp)
        return None

    def close(self) -> None:
        if self._link is not None:
            self._link.close()
            self._link = None
        if self._proc is not None:
            try:
                self._proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                # 只终止我们创建且尚未退出的 SDK 子进程。
                self._proc.kill()
                self._proc.wait()
            self._proc = None
        self._decoder = self._previous = None
        self._buffer.clear()
