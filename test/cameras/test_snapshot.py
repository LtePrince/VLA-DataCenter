"""使用合成双鱼眼、RGBD 画面和内存 CAN 验证下载，不打开实际设备。"""

import csv
import hashlib
import io
import json
import math
import re
import struct
import time
from types import SimpleNamespace
from unittest.mock import Mock
from zipfile import ZipFile

import pytest
from fastapi.testclient import TestClient

from vla_datacenter.api.app import create_app
from vla_datacenter.configs import get_arms
from vla_datacenter.inputs.cameras import gemini, x3
from vla_datacenter.runtime import Runtime
from vla_datacenter.runtime.camera import CameraHub
from vla_datacenter.runtime.collection.sampling import validate_frames

BASE = "/api/collection/cameras/"
cv2 = pytest.importorskip("cv2")
np = pytest.importorskip("numpy")


def _image(jpg):
    return cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_UNCHANGED)


@pytest.fixture
def scene():
    # 左镜头红色，右镜头边缘蓝色、中央 75% 绿色。
    image = np.full((720, 1440, 3), (0, 0, 255), np.uint8)
    image[:, 720:] = (255, 0, 0)
    image[90:630, 810:1350] = (0, 255, 0)
    yuyv = np.full((360, 640, 2), 128, np.uint8)
    raw = np.full((360, 640), 1200, np.uint16)
    ts = time.time_ns()
    return {
        "wrist": x3._wrist(image, ts, 850),
        "gemini": gemini._encode(
            SimpleNamespace(get_data=lambda: yuyv, get_timestamp_us=lambda: 12),
            SimpleNamespace(
                get_data=lambda: raw,
                get_timestamp_us=lambda: 14,
                get_depth_scale=lambda: 1,
            ),
            ts,
        ),
    }


def test_full_wrist_keeps_edges_and_recording_crop(scene):
    hub = CameraHub()
    hub._workers["wrist"] = Mock()
    hub._latest.update(scene)
    validate_frames(hub.frames(), time.time_ns())
    wrist = scene["wrist"]
    assert [s.name for s in wrist.streams] == ["wrist"]
    assert wrist.full_view.device_ns == wrist.streams[0].device_ns == 850_000_000
    full = next(hub.mjpeg("wrist-full")).split(b"\r\n\r\n")[1][:-2]
    small = next(hub.mjpeg("wrist")).split(b"\r\n\r\n")[1][:-2]
    assert full == wrist.full_view.data and small == wrist.streams[0].data
    assert _image(full).shape == (720, 720, 3)
    assert _image(full)[10, 10, 0] > 230
    assert _image(full)[360, 360, 1] > 230
    assert _image(small).shape == (540, 540, 3)
    assert _image(small)[10, 10, 1] > 230


@pytest.fixture
def snapshot_api(scene, monkeypatch):
    can = pytest.importorskip("can")
    pytest.importorskip("pyAgxArm")
    hub = Mock(spec=CameraHub)
    hub.status.return_value = {"wrist": True, "gemini": True}
    hub.next_frame.side_effect = lambda camera: scene[
        "wrist" if camera == "wrist" else "gemini"
    ]
    ts = scene["wrist"].received_ns / 1e9

    class Bus:
        def __init__(self, *, channel, **kwargs):
            self.offset = 0 if channel == get_arms()["left"].channel else 10
            self.ids = iter((0x2A5, 0x2A6, 0x2A7, 0x2A9))

        def __enter__(self):
            return self

        def __exit__(self, *args):
            pass

        def recv(self, timeout):
            key = next(self.ids, None)
            if key is None:
                time.sleep(timeout)
                return None
            self.offset += 1
            return can.Message(
                arbitration_id=key,
                timestamp=ts + 0.001,
                is_extended_id=False,
                data=struct.pack(">ii", self.offset * 1000, -self.offset * 1000),
            )

    factory = Mock(side_effect=Bus)
    monkeypatch.setattr(can, "Bus", factory)
    monkeypatch.setattr(can.interface, "Bus", factory)
    with TestClient(create_app(runtime_factory=lambda: Runtime(cameras=hub))) as client:
        yield client, hub, factory


@pytest.mark.parametrize("camera", ["wrist", "gemini", "depth"])
def test_snapshot_archives_actual_image_angles_and_stamps(snapshot_api, scene, camera):
    client, hub, factory = snapshot_api
    response = client.get(BASE + camera + "/snapshot")
    assert response.status_code == 200
    assert response.headers["content-type"] == "application/zip"
    assert response.headers["cache-control"] == "no-store"
    assert re.fullmatch(
        rf'attachment; filename="vla-{camera}-\d{{8}}-\d{{6}}-\d{{6}}\.zip"',
        response.headers["content-disposition"],
    )
    assert factory.call_count == 2
    hub.next_frame.assert_called_once_with(camera)
    hub.start.assert_not_called()
    hub.stop.assert_not_called()
    with ZipFile(io.BytesIO(response.content)) as archive:
        names = {"joints.json", "joints.csv", f"{camera}.jpg"}
        if camera == "depth":
            names.add("depth.png")
            assert archive.read("depth.png") == scene["gemini"].streams[1].data
            depth = _image(archive.read("depth.png"))
            assert depth.dtype == np.uint16 and depth[0, 0] == 1200
        assert set(archive.namelist()) == names and archive.testzip() is None
        jpg = archive.read(f"{camera}.jpg")
        if camera == "wrist":
            assert jpg == scene["wrist"].full_view.data
        elif camera == "gemini":
            assert jpg == scene["gemini"].streams[0].data
        else:
            assert jpg == gemini.depth_preview(scene["gemini"].streams[1].data)
        meta = json.loads(archive.read("joints.json"))
        rows = list(csv.DictReader(io.StringIO(archive.read("joints.csv").decode())))
    assert meta[camera]["sha256"] == hashlib.sha256(jpg).hexdigest()
    assert meta[camera]["received_ns"] == scene["wrist"].received_ns
    assert (
        meta[camera]["device_ns"]
        == {"wrist": 850000000, "gemini": 12000, "depth": 14000}[camera]
    )
    assert len(rows) == 14
    for side, base in (("left", 0), ("right", 10)):
        arm = meta["arms"][side]
        expected = [
            base + 1,
            -base - 1,
            base + 2,
            -base - 2,
            base + 3,
            -base - 3,
            base + 4,
        ]
        assert arm["position_deg"] == expected
        assert arm["position_rad"] == pytest.approx(list(map(math.radians, expected)))
        assert [g["id"] for g in arm["can_frames"]] == [
            "0x2a5",
            "0x2a6",
            "0x2a7",
            "0x2a9",
        ]
        part = [r for r in rows if r["arm"] == side]
        assert [float(r["position_deg"]) for r in part] == expected
        assert all(
            int(r["image_received_ns"]) == meta[camera]["received_ns"] for r in part
        )
        assert all(
            float(r["can_minus_image_received_ms"]) == pytest.approx(1, abs=0.001)
            for r in part
        )


def test_snapshot_refuses_missing_feedback_and_never_starts_preview(snapshot_api):
    client, hub, factory = snapshot_api
    path = BASE + "wrist/snapshot"
    assert (
        client.get(path, headers={"Origin": "https://example.org"}).status_code == 403
    )
    assert client.get(path + "?force=1").status_code == 400
    assert client.get(BASE + "wrist-full/snapshot").status_code == 422
    assert client.post(path).status_code == 405
    hub.status.return_value["wrist"] = False
    assert client.get(path).status_code == 503
    assert client.get(BASE + "wrist-full").status_code == 503
    factory.assert_not_called()
    hub.status.return_value["wrist"] = True
    factory.side_effect = OSError("no CAN link")
    failure = client.get(path)
    assert failure.status_code == 503 and "角度采样" in failure.json()["detail"]
    assert "content-disposition" not in failure.headers
    hub.start.assert_not_called()
    hub.next_frame.assert_not_called()
