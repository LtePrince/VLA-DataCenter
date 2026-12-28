"""用内存串口贯通 HTTP 标定、预览、保存与下一次左爪夹持。"""

import json
import struct
import sys
import time
from types import SimpleNamespace

from fastapi.testclient import TestClient

from vla_datacenter.api.app import create_app
from vla_datacenter.configs.gripper import load_gripper_config
from vla_datacenter.runtime.devices import open_devices
from vla_datacenter.runtime.gripper.worker import create_follower, validate_follower
from vla_datacenter.utils import control_lock as control

from .test_gripper_2080 import _CONFIG, MemoryPort

_URL = "/api/gripper/calibration"


class CalibrationPort(MemoryPort):
    """拆装后旧全闭点已低于软件下限。机械止挡分别在 2112 和 2921 格。"""

    def __init__(self):
        super().__init__()
        struct.pack_into("<HH", self.reg, 9, 1950, 3100)
        struct.pack_into("<H", self.reg, 31, 37)

    def write(self, request):
        # 仅替换位置指令的运动模型，普通读写和卸力沿用内存串口。
        if request[4:6] != bytes((3, 41)) or len(request) != 14:
            return super().write(request)
        assert self.is_open and not self.pending
        assert request[:4] == b"\xff\xff\x01\x0a" and sum(request[2:]) & 255 == 255
        self.writes.append(request[5:-1])
        self.reg[40] = 1
        self.reg[41:48] = request[6:-1]
        goal = struct.unpack_from("<H", self.reg, 42)[0]
        assert 1950 <= goal <= 3100
        position = max(2112, min(2921, goal))
        load = struct.unpack_from("<H", self.reg, 48)[0] if position != goal else 0
        struct.pack_into("<HHH", self.reg, 56, position, 0, load)
        struct.pack_into("<H", self.reg, 67, goal)
        self.pending = bytes.fromhex("ff ff 01 02 00 fc")
        return len(request)


def test_calibrate_preview_save_and_grip(tmp_path, monkeypatch):
    path = tmp_path / "gripper.json"
    config = json.loads(_CONFIG.read_bytes())
    config["port"] = "/dev/serial/by-id/usb-sim"
    path.write_text(json.dumps(config))
    path.chmod(0o600)
    monkeypatch.setenv("VLA_GRIPPER_CONFIG", str(path))
    monkeypatch.setenv("STELLAR_LOCK_DIR", str(tmp_path / "locks"))
    monkeypatch.setattr(control, "_PROC", tmp_path)
    port = CalibrationPort()
    settings = (port.reg[41], port.reg[46:50])
    monkeypatch.setitem(
        sys.modules, "serial", SimpleNamespace(Serial=lambda **kw: port)
    )

    with TestClient(create_app()) as client:
        response = client.post(f"{_URL}/start", json={"confirmed": True})
        assert response.status_code == 202, response.text
        deadline = time.monotonic() + 5
        while True:
            status = client.get(_URL).json()
            if status["state"] not in ("starting", "closing", "opening"):
                break
            assert time.monotonic() < deadline, status
            time.sleep(0.02)
        assert status["state"] == "ready", status
        assert status["job_id"] == response.json()["job_id"]
        assert not port.is_open and not port.reg[40]
        assert (port.reg[41], port.reg[46:50]) == settings
        expected = dict(closed_count=2112, open_count=2921, offset_raw=37)
        assert (
            status["current"]["closed_count"] == config["calibration"]["closed_count"]
        )
        assert expected.items() <= status["result"].items()
        assert status["current"]["target_open_count"] == 937
        assert status["result"]["target_open_mm"] == 110
        assert status["result"]["target_open_count"] == 2612
        assert status["result"]["grip_count"] == 2012
        assert json.loads(path.read_bytes()) == config
        writes = port.writes.copy()
        saved = client.post(f"{_URL}/save", json={"job_id": status["job_id"]})
        assert saved.status_code == 200, saved.text
        assert port.writes == writes
        assert saved.json()["current"] == status["result"]
        config["calibration"].update(expected)
        assert json.loads(path.read_bytes()) == config

    # 从磁盘重新构造夹爪，检查发出的真实寄存器值及机械止挡处的反馈。
    current = load_gripper_config()
    follower = create_follower(current)
    with open_devices(follower):
        validate_follower(follower.read(), current)
        assert follower.move(1.0)
        assert follower.state.goal == follower.state.position == 2612
        assert port.writes[-1] == struct.pack("<BBHHH", 41, 20, 2612, 0, 400)
        follower.grip()
        assert port.writes[-1] == struct.pack("<BBHHH", 41, 20, 2012, 0, 400)
        assert follower.state.goal == 2012 and follower.state.position == 2112
