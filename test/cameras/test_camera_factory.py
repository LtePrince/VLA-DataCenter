from functools import partial

import pytest

from vla_datacenter.inputs.cameras import (
    Camera,
    CameraFactory,
    CameraFrame,
    StreamFrame,
)
from vla_datacenter.runtime.devices import open_devices


class FakeVideoCamera:
    def __init__(self, encoding: str = "h264") -> None:
        self.encoding = encoding
        self.opened = False

    def open(self) -> None:
        self.opened = True

    def close(self) -> None:
        self.opened = False

    def read(self, timeout_s: float) -> CameraFrame:
        if not self.opened:
            raise RuntimeError("相机尚未打开")
        return CameraFrame(100, (StreamFrame("video", self.encoding, b"video"),))


class FakeRgbdCamera(FakeVideoCamera):
    def read(self, timeout_s: float) -> CameraFrame:
        if not self.opened:
            raise RuntimeError("相机尚未打开")
        color = StreamFrame("color", "jpeg", b"color", device_ns=11)
        depth = StreamFrame("depth", "png", b"depth", device_ns=12)
        return CameraFrame(101, (color, depth))


def test_multiple_cameras_share_one_interface_and_device_lifecycle() -> None:
    factory = CameraFactory()
    factory.register("video", partial(FakeVideoCamera, encoding="h265"))
    factory.register("rgbd", FakeRgbdCamera)

    video = factory.create("video")
    rgbd = factory.create("rgbd")
    assert isinstance(video, Camera) and isinstance(rgbd, Camera)
    assert factory.create("video") is not video
    with pytest.raises(RuntimeError, match="尚未打开"):
        video.read(0.1)

    with open_devices(video, rgbd):
        frame = video.read(0.1)
        pair = rgbd.read(0.1)
        assert frame and frame.streams[0].encoding == "h265"
        assert pair and pair.received_ns == 101
        assert [(s.name, s.device_ns) for s in pair.streams] == [
            ("color", 11),
            ("depth", 12),
        ]

    with pytest.raises(RuntimeError, match="尚未打开"):
        rgbd.read(0.1)


def test_registry_is_local_and_rejects_unknown_or_duplicate_types() -> None:
    factory = CameraFactory()
    factory.register("video", FakeVideoCamera)
    with pytest.raises(ValueError, match="未注册"):
        CameraFactory().create("video")
    with pytest.raises(ValueError, match="已注册"):
        factory.register("video", FakeRgbdCamera)
    with pytest.raises(ValueError, match="为空"):
        factory.register(" ", FakeVideoCamera)


def test_frame_requires_distinct_streams() -> None:
    stream = StreamFrame("video", "h264", b"video")
    with pytest.raises(ValueError, match="至少"):
        CameraFrame(0, ())
    with pytest.raises(ValueError, match="重复"):
        CameraFrame(0, (stream, stream))
