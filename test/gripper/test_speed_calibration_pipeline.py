"""用内存串口贯通 HTTP 速度校正、寄存器回读和重连。"""

import json
import struct
import sys
import time
from types import SimpleNamespace

import pytest
from fastapi.testclient import TestClient

from vla_datacenter.api.app import create_app
from vla_datacenter.configs.gripper import load_gripper_config
from vla_datacenter.runtime.devices import open_devices
from vla_datacenter.runtime.gripper.worker import create_follower
from vla_datacenter.utils import control_lock as control

from .test_gripper_2080 import _CLOSED, _CONFIG, _DISABLE, _GRIP, _OPEN, MemoryPort

_URL = "/api/gripper/calibration"


class SpeedPort(MemoryPort):
    """模拟限矩始终为 20%，空爪到位后负载才从 19.9% 升至 20%。"""

    def __init__(self):
        super().__init__()
        self.reg[41] = 20
        struct.pack_into("<HH", self.reg, 46, 400, 200)
        struct.pack_into("<H", self.reg, 56, _CLOSED)
        self.closing_at = None
        self.blocked = False
        self.limit_reads = 0
        self.speed_read_back = False

    def write(self, request):
        if request[4] == 2:
            if self.closing_at is not None:
                elapsed = time.monotonic() - self.closing_at
                if self.blocked:
                    position, load = 600, 200
                elif elapsed < 0.5:
                    position, load = 600, 60
                else:
                    position, load = _CLOSED, 199 if elapsed < 0.6 else 200
                struct.pack_into("<HHH", self.reg, 56, position, 0, load)
                if load == 200:
                    self.limit_reads += 1
            if self.writes and self.writes[-1][0] == 46:
                self.speed_read_back = True
        elif request[5:-1] == _GRIP:
            self.closing_at = time.monotonic()
        elif request[5:-1] == _DISABLE:
            self.closing_at = None
        return super().write(request)


@pytest.fixture
def site(tmp_path, monkeypatch):
    path = tmp_path / "gripper.json"
    config = json.loads(_CONFIG.read_bytes())
    config["port"] = "/dev/serial/by-id/usb-sim"
    path.write_text(json.dumps(config))
    path.chmod(0o600)
    monkeypatch.setenv("VLA_GRIPPER_CONFIG", str(path))
    monkeypatch.setenv("STELLAR_LOCK_DIR", str(tmp_path / "locks"))
    monkeypatch.setattr(control, "_PROC", tmp_path)
    port = SpeedPort()
    monkeypatch.setitem(
        sys.modules, "serial", SimpleNamespace(Serial=lambda **kw: port)
    )
    return path, port


def _run():
    with TestClient(create_app()) as client:
        start = client.post(f"{_URL}/speed", json={"confirmed": True})
        assert start.status_code == 202, start.text
        deadline = time.monotonic() + 5
        while True:
            status = client.get(_URL).json()
            assert status["kind"] == "speed"
            assert status["job_id"] == start.json()["job_id"]
            assert status["result"] is None
            if status["state"] not in ("starting", "opening", "closing"):
                return status
            assert time.monotonic() < deadline, status
            time.sleep(0.02)


def test_speed_calibration_waits_for_load_and_reuses_saved_speed(site):
    path, port = site
    original = json.loads(path.read_bytes())
    status = _run()
    assert status["state"] == "saved", status
    assert status["target_close_s"] == 1.0
    result = status["speed_result"]
    assert result["distance_mm"] == 110 and result["old_speed"] == 400
    assert result["end_load"] == 200 and port.limit_reads == 1
    elapsed = result["elapsed_s"]
    assert elapsed >= 0.6
    assert result["measured_mm_s"] == pytest.approx(110 / elapsed)
    speed = round(400 * elapsed / 1.0)
    assert result["new_speed"] == status["speed"] == speed
    assert not port.is_open and not port.reg[40]
    assert port.writes[port.writes.index(_OPEN) :] == [
        _OPEN,
        _GRIP,
        _DISABLE,
        struct.pack("<BH", 46, speed),
    ]
    assert port.speed_read_back and port.reg[41] == 20
    assert json.loads(path.read_bytes()) == {**original, "speed": speed}

    follower = create_follower(load_gripper_config())
    with open_devices(follower):
        assert follower.move(1.0)
        assert port.writes[-1] == struct.pack("<BBHHH", 41, 20, 937, 0, speed)


def test_speed_calibration_obstruction_disables_without_saving(site):
    path, port = site
    original = path.read_bytes()
    port.blocked = True
    status = _run()
    assert status["state"] == "failed" and status["error"]
    assert status["speed_result"] is None
    assert port.writes[port.writes.index(_OPEN) :] == [_OPEN, _GRIP, _DISABLE]
    assert not port.is_open and not port.reg[40]
    assert path.read_bytes() == original
