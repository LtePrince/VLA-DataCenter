"""Orbbec Gemini 彩色与硬件对齐的 Y16 深度流，同一线程持有 SDK 管线。"""

import math
import tempfile
import time
import xml.etree.ElementTree as ET
from pathlib import Path

from vla_datacenter.types.frames import CameraFrame, StreamFrame

_WIDTH, _HEIGHT, _FPS = 640, 360, 15


def _context(sdk):
    base = Path(sdk.__file__).parent
    for folder in (base, base / "config"):
        config = folder / "OrbbecSDKConfig.xml"
        if config.is_file():
            break
    else:
        raise RuntimeError("缺少 OrbbecSDKConfig.xml")
    # 使用本进程专用配置，不改写 SDK 或其他相机程序的配置。
    tree = ET.parse(config)
    backend = tree.find(".//LinuxUVCBackend")
    if backend is None:
        raise RuntimeError("Orbbec SDK 不支持 V4L2")
    backend.text = "V4L2"
    log = tree.find(".//FileLogLevel")
    if log is not None:
        log.text = "5"
    with tempfile.NamedTemporaryFile(suffix=".xml") as fp:
        tree.write(fp, encoding="utf-8")
        fp.flush()
        return sdk.Context(fp.name)


def _encode(color, depth, received_ns: int) -> CameraFrame:
    import cv2
    import numpy as np

    yuyv = np.frombuffer(color.get_data(), dtype=np.uint8)
    bgr = cv2.cvtColor(yuyv.reshape(_HEIGHT, _WIDTH, 2), cv2.COLOR_YUV2BGR_YUY2)
    raw = np.frombuffer(depth.get_data(), dtype=np.uint16).reshape(_HEIGHT, _WIDTH)
    scale = float(depth.get_depth_scale())
    if not math.isfinite(scale) or scale <= 0:
        raise RuntimeError("Gemini 深度比例无效")
    # 与 UMI 的存储单位一致。硬件默认比例 1 时原样编码，0 保持为未测量。
    mm = raw if scale == 1 else np.rint(raw * scale).clip(0, 65535).astype(np.uint16)
    ok_color, jpg = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 90])
    ok_depth, png = cv2.imencode(".png", mm, [cv2.IMWRITE_PNG_COMPRESSION, 1])
    if not (ok_color and ok_depth):
        raise RuntimeError("Gemini 帧编码失败")
    return CameraFrame(
        received_ns,
        (
            StreamFrame(
                "gemini", "jpeg", jpg.tobytes(), color.get_timestamp_us() * 1000
            ),
            StreamFrame("depth", "png", png.tobytes(), depth.get_timestamp_us() * 1000),
        ),
    )


def depth_preview(png: bytes) -> bytes:
    """只对预览做伪彩，300 至 3000 mm 从红到蓝，未测量位置为黑色。"""
    import cv2
    import numpy as np

    mm = cv2.imdecode(np.frombuffer(png, dtype=np.uint8), cv2.IMREAD_UNCHANGED)
    if mm is None or mm.ndim != 2 or mm.dtype != np.uint16:
        raise ValueError("无效的深度帧")
    level = np.clip((3000 - mm.astype(np.float32)) * (255 / 2700), 0, 255)
    bgr = cv2.applyColorMap(level.astype(np.uint8), cv2.COLORMAP_JET)
    bgr[mm == 0] = 0
    ok, jpg = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 85])
    if not ok:
        raise RuntimeError("深度预览编码失败")
    return jpg.tobytes()


class GeminiCamera:
    def __init__(self):
        self._pipe = self._context = None

    def open(self) -> None:
        import pyorbbecsdk as sdk

        ctx = _context(sdk)
        devices = ctx.query_devices()
        if devices.get_count() != 1:
            raise RuntimeError("未找到唯一的 Gemini 相机")
        device = devices.get_device_by_index(0)
        if "gemini" not in device.get_device_info().get_name().lower():
            raise RuntimeError("已连接的相机不是 Gemini")
        pipe = sdk.Pipeline(device)
        color = pipe.get_stream_profile_list(
            sdk.OBSensorType.COLOR_SENSOR
        ).get_video_stream_profile(_WIDTH, _HEIGHT, sdk.OBFormat.YUYV, _FPS)
        modes = pipe.get_d2c_depth_profile_list(color, sdk.OBAlignMode.HW_MODE)
        profiles = (
            modes.get_stream_profile_by_index(i).as_video_stream_profile()
            for i in range(modes.get_count())
        )
        depth = max(
            (
                p
                for p in profiles
                if p.get_format() == sdk.OBFormat.Y16 and p.get_fps() == _FPS
            ),
            key=lambda p: p.get_width(),
            default=None,
        )
        if depth is None:
            raise RuntimeError("Gemini 不支持指定的硬件对齐模式")
        config = sdk.Config()
        config.enable_stream(color)
        config.enable_stream(depth)
        config.set_align_mode(sdk.OBAlignMode.HW_MODE)
        pipe.enable_frame_sync()
        pipe.start(config)
        self._context, self._pipe = ctx, pipe

    def read(self, timeout_s: float) -> CameraFrame | None:
        import pyorbbecsdk as sdk

        if self._pipe is None:
            raise RuntimeError("Gemini 尚未打开")
        pair = self._pipe.wait_for_frames(max(1, int(timeout_s * 1000)))
        if pair is None:
            return None
        received_ns = time.time_ns()
        color = pair.get_color_frame()
        depth = pair.get_depth_frame()
        if color is None or depth is None:
            return None
        for frame, fmt in ((color, sdk.OBFormat.YUYV), (depth, sdk.OBFormat.Y16)):
            if (frame.get_width(), frame.get_height(), frame.get_format()) != (
                _WIDTH,
                _HEIGHT,
                fmt,
            ):
                raise RuntimeError("Gemini 帧格式或硬件对齐尺寸异常")
        return _encode(color, depth, received_ns)

    def close(self) -> None:
        try:
            if self._pipe is not None:
                self._pipe.stop()
        finally:
            self._pipe = self._context = None
