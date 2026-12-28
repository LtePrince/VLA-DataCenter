"""选择预览画面，按需将深度 PNG 转成伪彩 JPEG 并输出 MJPEG。"""

from collections.abc import Iterable, Iterator

from vla_datacenter.inputs.cameras.gemini import depth_preview
from vla_datacenter.types.frames import CameraFrame, StreamFrame

CAMERA_SOURCE = {
    "wrist": "wrist",
    "wrist-full": "wrist",
    "gemini": "gemini",
    "depth": "gemini",
}


def camera_stream(frame: CameraFrame, camera: str) -> StreamFrame:
    if camera == "wrist-full":
        if frame.full_view is None:
            raise RuntimeError("腕部完整鱼眼画面未就绪")
        return frame.full_view
    for stream in frame.streams:
        if stream.name == camera:
            return stream
    raise RuntimeError("相机画面不完整")


def mjpeg(camera: str, frames: Iterable[CameraFrame]) -> Iterator[bytes]:
    for frame in frames:
        stream = camera_stream(frame, camera)
        jpg = depth_preview(stream.data) if camera == "depth" else stream.data
        header = (
            b"--frame\r\nContent-Type: image/jpeg\r\n"
            + f"Content-Length: {len(jpg)}\r\n\r\n".encode()
        )
        yield header + jpg + b"\r\n"
