"""仅使用内存相机、模拟 /proc、合成图像与本机套接字，从不枚举实际设备。"""

import socket
import threading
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
from vla_datacenter.runtime.camera import CameraHub


@pytest.fixture
def camera_nodes(tmp_path):
    usb = tmp_path / "bus/usb/devices"
    for node, vendor, model, product, bus, number in (
        ("1-10", "2e1a", "0002", "Insta360 X3", "1", "49"),
        ("1-11", "2e1a", "ffff", "Other model", "1", "50"),
        ("2-2", "2bc5", "0670", "Orbbec(R) Gemini(TM)", "2", "3"),
    ):
        device = usb / node
        device.mkdir(parents=True)
        for key, value in (
            ("idVendor", vendor),
            ("idProduct", model),
            ("product", product),
            ("busnum", bus),
            ("devnum", number),
        ):
            (device / key).write_text(value)
    video = tmp_path / "class/video4linux/video2"
    video.mkdir(parents=True)
    (video / "name").write_text("Orbbec(R) Gemini(TM): Orbbec Ge")
    interface = usb / "2-2/2-2:1.2"
    interface.mkdir()
    (video / "device").symlink_to(interface)
    proc = tmp_path / "proc"
    proc.mkdir()
    return proc, tmp_path


@pytest.mark.parametrize(
    ("kind", "command"),
    [
        (
            "wrist",
            "python\0collector.py\0--preview-x3-script\0/path/wrist_cam_streamer.py",
        ),
        ("wrist", "/path/x3_live"),
        ("wrist", "/path/vla-x3-capture"),
        ("gemini", "python\0/path/gemini_preview.py"),
        ("gemini", "python\0/path/gemini_capture.py"),
    ],
)
def test_command_line_alone_does_not_claim_camera(camera_nodes, kind, command):
    proc, sys = camera_nodes
    process = proc / "4079312"
    (process / "fd").mkdir(parents=True)
    (process / "cmdline").write_bytes(command.encode() + b"\0")
    (process / "fd/9").symlink_to("/tmp/x3.log")
    assert ownership.occupied_by(kind, proc, sys) is None


@pytest.mark.parametrize(
    ("kind", "node"),
    [
        ("wrist", "/dev/bus/usb/001/049"),
        ("gemini", "/dev/bus/usb/002/003"),
        ("gemini", "/dev/video2"),
    ],
)
def test_descriptor_identifies_owner_until_release(camera_nodes, kind, node):
    proc, sys = camera_nodes
    fd = proc / "192/fd"
    fd.mkdir(parents=True)
    # 即使没有可读的 cmdline，设备句柄仍能确认占用者。
    (fd / "8").symlink_to(node)
    assert ownership.occupied_by(kind, proc, sys) == 192
    (fd / "8").unlink()
    assert ownership.occupied_by(kind, proc, sys) is None


def test_unrelated_model_from_same_vendor_is_not_x3(camera_nodes):
    proc, sys = camera_nodes
    fd = proc / "193/fd"
    fd.mkdir(parents=True)
    (fd.parent / "cmdline").write_bytes(b"other\0")
    (fd / "5").symlink_to("/dev/bus/usb/001/050")
    assert ownership.occupied_by("wrist", proc, sys) is None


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


def test_thread_start_failure_allows_shutdown_and_retry(cameras, monkeypatch):
    hub, wrist, rgbd = cameras

    def fail_start(_thread):
        raise RuntimeError("线程启动失败")

    with monkeypatch.context() as patch:
        patch.setattr(threading.Thread, "start", fail_start)
        with pytest.raises(RuntimeError, match="线程启动失败"):
            hub.start()
    assert not hub.status()["user_on"]
    hub.stop()
    hub.start()
    _wait(lambda: hub.status()["wrist"] and hub.status()["gemini"])
    assert wrist.opens == rgbd.opens == 1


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


def test_snapshots_wait_for_fresh_frames_on_existing_devices(cameras):
    hub, wrist, rgbd = cameras
    with pytest.raises(RuntimeError, match="预览已关闭"):
        hub.next_frame("wrist")
    hub.start()
    _wait(lambda: hub.status()["wrist"] and hub.status()["gemini"])
    for camera, source in (
        ("wrist", "wrist"),
        ("gemini", "gemini"),
        ("depth", "gemini"),
    ):
        previous = hub.frames()[source]
        requested = time.time_ns()
        fresh = hub.next_frame(camera)
        assert fresh is not previous and fresh.received_ns >= requested
        assert fresh.streams == previous.streams
    assert wrist.opens == rgbd.opens == 1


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
