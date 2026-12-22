"""仅使用内存相机、模拟 /proc、合成图像与本机套接字，从不枚举实际设备。"""

import socket
import time
from fractions import Fraction
from types import SimpleNamespace

import pytest

from vla_datacenter.inputs.cameras import (
    CameraFactory,
    CameraFrame,
    StreamFrame,
    gemini,
    ownership,
    x3,
)
from vla_datacenter.runtime.cameras import CameraHub


@pytest.mark.parametrize(
    ("kind", "program"),
    [
        ("wrist", "x3_live"),
        ("wrist", "wrist_cam_streamer.py"),
        ("gemini", "gemini_preview.py"),
        ("gemini", "gemini_capture.py"),
    ],
)
def test_known_owner_before_it_has_opened_the_device(tmp_path, kind, program):
    process = tmp_path / "proc" / "234"
    process.mkdir(parents=True)
    (process / "cmdline").write_bytes(f"python\0-u\0/path/{program}\0".encode())
    assert ownership.occupied_by(kind, process.parent, tmp_path) == 234


def test_usb_and_video_descriptor_conflicts(tmp_path):
    proc = tmp_path / "proc"
    fd = proc / "192" / "fd"
    fd.mkdir(parents=True)
    (fd.parent / "cmdline").write_bytes(b"unknown\0")
    (fd / "8").symlink_to("/dev/video2")
    (fd / "11").symlink_to("/dev/bus/usb/003/012")
    video = tmp_path / "class/video4linux/video2"
    video.mkdir(parents=True)
    (video / "name").write_text("Orbbec Gemini")
    usb = tmp_path / "bus/usb/devices/3-1"
    usb.mkdir(parents=True)
    for key, value in (("idVendor", "2e1a"), ("busnum", "3"), ("devnum", "12")):
        (usb / key).write_text(value)
    assert ownership.occupied_by("wrist", proc, tmp_path) == 192
    assert ownership.occupied_by("gemini", proc, tmp_path) == 192


def _wait(predicate):
    end = time.monotonic() + 2
    while not predicate():
        assert time.monotonic() < end
        time.sleep(0.005)


class SyntheticCamera:
    def __init__(self, kind, streams):
        self.kind = kind
        self.streams = streams
        self.opens = self.closes = 0

    def open(self):
        self.opens += 1

    def read(self, timeout_s):
        time.sleep(0.01)
        return CameraFrame(time.time_ns(), self.streams)

    def close(self):
        self.closes += 1


@pytest.fixture
def cameras(monkeypatch, tmp_path):
    monkeypatch.setenv("VLA_CAMERA_LOCK_DIR", str(tmp_path))
    monkeypatch.setattr(ownership, "occupied_by", lambda kind: None)
    wrist = SyntheticCamera("wrist", (StreamFrame("wrist", "jpeg", b"abc"),))
    rgbd = SyntheticCamera(
        "gemini",
        (StreamFrame("gemini", "jpeg", b"rgb"), StreamFrame("depth", "png", b"raw")),
    )
    factory = CameraFactory()
    factory.register("wrist", lambda: wrist)
    factory.register("gemini", lambda: rgbd)
    hub = CameraHub(factory)
    try:
        yield hub, wrist, rgbd
    finally:
        hub.stop()


def test_no_auto_open_partial_conflict_retry_and_stop(cameras, monkeypatch):
    hub, wrist, rgbd = cameras
    conflicts = {"gemini": 324}
    monkeypatch.setattr(ownership, "occupied_by", conflicts.get)
    assert not hub.status()["user_on"]
    assert hub.frames() == {}
    assert list(hub.mjpeg("wrist")) == []
    assert wrist.opens == rgbd.opens == 0
    hub.start()
    _wait(lambda: hub.status()["wrist"] and hub.status()["error"])
    assert "324" in hub.status()["error"] and rgbd.opens == 0
    assert list(hub.frames()) == ["wrist"]
    conflicts.clear()
    hub.start()
    _wait(lambda: hub.status()["gemini"])
    assert hub.status()["error"] is None
    assert wrist.opens == rgbd.opens == 1
    with pytest.raises(RuntimeError, match="另一采集实例"):
        with ownership.camera_lease("gemini"):
            pytest.fail("重入锁")
    output = hub.mjpeg("wrist")
    assert next(output) == (
        b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: 3\r\n\r\nabc\r\n"
    )
    assert next(hub.mjpeg("gemini")).endswith(b"rgb\r\n")
    hub.stop()
    assert wrist.closes == rgbd.closes == 1
    assert hub.frames() == {} and not hub.status()["user_on"]
    assert list(output) == []


def test_both_busy_no_open_or_repeated_attempts(cameras, monkeypatch):
    hub, wrist, rgbd = cameras
    monkeypatch.setattr(ownership, "occupied_by", lambda kind: 123)
    hub.start()
    _wait(lambda: not hub.status()["user_on"])
    assert hub.status()["error"].count("PID 123") == 2
    assert not (wrist.opens or rgbd.opens)


def test_failure_removes_stale_frame_and_releases_camera(cameras, monkeypatch):
    hub, wrist, _ = cameras
    hub.start()
    _wait(lambda: hub.status()["wrist"])

    def fail(timeout_s):
        raise RuntimeError("断开")

    monkeypatch.setattr(wrist, "read", fail)
    _wait(lambda: hub.status()["error"])
    assert "断开" in hub.status()["error"]
    assert wrist.closes == 1 and not hub.status()["wrist"]
    assert "wrist" not in hub.frames()


def test_rgbd_alignment_lossless_png_and_display_only_coloring(cameras):
    cv2 = pytest.importorskip("cv2")
    np = pytest.importorskip("numpy")
    hub, _, rgbd = cameras
    yuyv = np.full((360, 640, 2), 128, dtype=np.uint8)
    raw = np.zeros((360, 640), dtype=np.uint16)
    raw[:, 100:300] = 300
    raw[:, 300:] = 3000
    color = SimpleNamespace(get_data=lambda: yuyv, get_timestamp_us=lambda: 112)
    depth = SimpleNamespace(
        get_data=lambda: raw, get_timestamp_us=lambda: 115, get_depth_scale=lambda: 1
    )
    frame = gemini._encode(color, depth, 777)
    rgbd.streams = frame.streams
    assert frame.received_ns == 777
    assert [s.device_ns for s in frame.streams] == [112000, 115000]
    assert [s.encoding for s in frame.streams] == ["jpeg", "png"]
    hub.start()
    _wait(lambda: hub.status()["gemini"])
    jpg = next(hub.mjpeg("depth")).split(b"\r\n\r\n", 1)[1]
    image = cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
    assert image.shape == (360, 640, 3)
    assert max(image[100, 10]) < 10
    assert image[100, 200, 2] > image[100, 200, 0]
    assert image[100, 500, 2] < image[100, 500, 0]
    png = hub.frames()["gemini"].streams[1].data
    actual = cv2.imdecode(np.frombuffer(png, dtype=np.uint8), cv2.IMREAD_UNCHANGED)
    assert actual.dtype == np.uint16
    np.testing.assert_array_equal(actual, raw)


def test_x3_decodes_partial_records_with_right_lens_and_camera_time():
    av = pytest.importorskip("av")
    cv2 = pytest.importorskip("cv2")
    np = pytest.importorskip("numpy")
    image = np.zeros((64, 128, 3), dtype=np.uint8)
    image[:, 64:, 2] = 220
    encoder = av.CodecContext.create("libx264", "w")
    encoder.width = 128
    encoder.height = 64
    encoder.pix_fmt = "yuv420p"
    encoder.time_base = Fraction(1, 30)
    encoder.options = {"tune": "zerolatency", "preset": "ultrafast"}
    wire = bytearray()
    for i in range(3):
        frame = av.VideoFrame.from_ndarray(image, format="bgr24")
        for packet in encoder.encode(frame):
            wire += x3._HEADER.pack(packet.size, 1, 100 + i, 999 + i)
            wire += bytes(packet)
    cam = x3.X3Camera()
    cam._link, peer = socket.socketpair()
    try:
        peer.sendall(wire[:32])
        assert cam.read(0.01) is None
        peer.sendall(wire[32:])
        result = cam.read(1.0)
        assert result.received_ns == 999
        wrist = result.streams[0]
        assert (wrist.name, wrist.device_ns) == ("wrist", 100_000_000)
        cropped = cv2.imdecode(np.frombuffer(wrist.data, dtype=np.uint8), 1)
        assert cropped.shape == (48, 48, 3)
        assert cropped[:, :, 2].mean() > 200
    finally:
        peer.close()
        cam.close()
