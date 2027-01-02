"""X3 SDK 专用采集子进程与双鱼眼解码。浏览器和录像共享右半工作区镜头。"""

import logging
import os
import socket
import struct
import subprocess
import sys
import time
from collections import deque
from fractions import Fraction
from pathlib import Path

from vla_datacenter.types.frames import CameraFrame, StreamFrame

from .x3_h264 import LowDelayH264

_HEADER = struct.Struct("=IBqq")
_CODECS = {1: "h264", 2: "hevc"}
_TIME_BASE = Fraction(1, 30)
_log = logging.getLogger(__name__)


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


class _Decoder:
    """单次连接的解码状态。PTS 是来源编号，不用于推算实际时间。"""

    def __init__(self, fmt: int):
        self.fmt = fmt
        self._fast = LowDelayH264() if fmt == 1 else None
        self._codec = None
        self._unparsed = deque()
        self._stamps: dict[int, tuple[int, int]] = {}
        self._next = 0

    def feed(self, payload: bytes, host_ns: int, device_ms: int):
        import av

        data = self._fast.prepare(payload, device_ms) if self._fast else None
        if self._fast and data is None:
            # 首包未匹配，或新的完整关键帧携带了不同的参数集。
            # 不把改过的 SPS 或旧参考帧带入常规解码器。
            self._fast = None
            self._codec = None

        if self._codec is None:
            self._codec = av.CodecContext.create(_CODECS[self.fmt], "r")
            self._codec.thread_count = 1
            if self._fast is not None:
                self._codec.options = {"err_detect": "explode"}
            _log.info(
                "X3 %s 使用%s解码",
                _CODECS[self.fmt],
                "低延迟" if self._fast else "常规",
            )

        if data is not None:
            yield from self._decode(av.Packet(data), host_ns, device_ms)
            return

        # 常规路径仍需要解析器。按实际交付的字节认领源包，不能用
        # 触发解析或解码的当前包时间。无法唯一对应时拒绝写入错标帧。
        self._unparsed.append((payload, host_ns, device_ms))
        for packet in self._codec.parse(payload):
            if not self._unparsed:
                raise RuntimeError("X3 一个输入包包含多幅画面")
            source, host, ms = self._unparsed.popleft()
            if bytes(packet) != source:
                raise RuntimeError("X3 解析出的画面与源包边界不符")
            yield from self._decode(packet, host, ms)
        if len(self._unparsed) > 1:
            raise RuntimeError("X3 无法确认完整视频包")

    def _decode(self, packet, host_ns, device_ms):
        key = self._next
        self._next += 1
        packet.pts = key
        packet.time_base = _TIME_BASE
        if self._fast is not None:
            packet.dts = key
        self._stamps[key] = host_ns, device_ms
        images = self._codec.decode(packet)
        if self._fast is not None and (
            len(images) != 1
            or images[0].pts != key
            or (images[0].width, images[0].height) != (1440, 720)
            or images[0].pict_type not in (1, 2)
        ):
            raise RuntimeError("X3 低延迟解码未按源包顺序逐帧输出")
        for image in images:
            stamp = self._stamps.pop(image.pts, None)
            if stamp is None or image.is_corrupt:
                raise RuntimeError("X3 解码帧损坏或无法追溯源时间")
            yield image, stamp
        # 限制异常码流中未返回的帧数，正常重排不依赖固定深度。
        if len(self._stamps) > 32:
            raise RuntimeError("X3 解码器积压过多未匹配的视频包")


class X3Camera:
    def __init__(self):
        self._proc = None
        self._link = None
        self._decoder: _Decoder | None = None
        self._buffer = bytearray()
        self._pending = deque()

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
        if self._link is None:
            raise RuntimeError("X3 尚未打开")
        end = time.monotonic() + timeout_s
        while not self._pending:
            if not self._receive(_HEADER.size, end):
                return None
            size, fmt, ms, host_ns = _HEADER.unpack_from(self._buffer)
            if fmt not in _CODECS or not 0 < size <= 8 * 1024 * 1024:
                raise RuntimeError("X3 采集数据包异常")
            stop = _HEADER.size + size
            if not self._receive(stop, end):
                return None
            payload = bytes(self._buffer[_HEADER.size : stop])
            del self._buffer[:stop]
            if self._decoder is None:
                self._decoder = _Decoder(fmt)
            elif fmt != self._decoder.fmt:
                raise RuntimeError("X3 连接中的视频编码发生变化，请重新打开")
            self._pending.extend(self._decoder.feed(payload, host_ns, ms))
        image, stamp = self._pending.popleft()
        return _wrist(image.to_ndarray(format="bgr24"), *stamp)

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
        self._decoder = None
        self._pending.clear()
        self._buffer.clear()
