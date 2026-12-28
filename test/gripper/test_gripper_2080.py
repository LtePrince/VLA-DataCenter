"""2080 扳机联调。使用真实夹爪驱动和协议，以内存设备替代 pySerial 和 SDK。"""

import json
import struct
import sys
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from vla_datacenter.drivers.gripper import AgxGripper, agx
from vla_datacenter.runtime.gripper import pair as grippers

from .test_st3215_feedback import _REGISTERS

_CONFIG = Path(__file__).resolve().parents[2] / "configs/gripper_2080.json"
# 2080 全行程 287～1339 格对应 0～178 mm，110 mm 的工作目标取整到 937 格。
_CLOSED = 287
_MAX_OPEN = 1339
_OPEN_GOAL = 937
_OPEN_MM = (_OPEN_GOAL - _CLOSED) * 178 / (_MAX_OPEN - _CLOSED)
_GRIP_GOAL = _CLOSED - 100
_CONTACT = _CLOSED + 7


class MemoryPort:
    """回放舵机寄存器。抓取时模拟薄物体阻挡，卸力后一帧仍报告旧负载。"""

    def __init__(self):
        self.reg = bytearray(_REGISTERS)
        self.writes = []
        self.pending = b""
        self.timeout = 0.010
        self.is_open = False
        self.unload_reads = 0
        self.reject_grip = False
        self.obstruct_open = False

    def open(self):
        self.is_open = True

    def close(self):
        self.is_open = False

    @property
    def in_waiting(self):
        return len(self.pending)

    def write(self, request):
        assert self.is_open and not self.pending
        assert request[:3] == b"\xff\xff\x01" and len(request) == request[3] + 4
        assert sum(request[2:]) & 255 == 255
        opcode, params = request[4], request[5:-1]
        data = b""
        error = 0
        if opcode == 2:
            assert params == bytes((3, 68))
            data = bytes(self.reg[3:])
            if self.unload_reads:
                self.unload_reads -= 1
                struct.pack_into("<H", self.reg, 60, 0)
                struct.pack_into("<H", self.reg, 69, 0)
        elif opcode == 3:
            self.writes.append(params)
            address, payload = params[0], params[1:]
            self.reg[address : address + len(payload)] = payload
            if params == bytes((40, 0)):
                self.unload_reads = 2 if self.reg[60] > 50 else 0
            elif address == 41 and len(payload) == 7:
                _, goal, _, _ = struct.unpack("<BHHH", payload)
                self.reg[40] = 1
                struct.pack_into("<H", self.reg, 67, goal)
                if goal == _GRIP_GOAL:
                    struct.pack_into("<HHH", self.reg, 56, _CONTACT, 0, 200)
                    struct.pack_into("<H", self.reg, 69, 0x8000 | 47)
                    if self.reject_grip:
                        error = 0x20
                else:
                    assert _CLOSED <= goal <= _MAX_OPEN
                    assert not self.unload_reads and self.reg[60] == 0
                    load = 301 if self.obstruct_open else 0
                    struct.pack_into("<HHH", self.reg, 56, goal, 0, load)
        else:
            assert opcode == 1 and not params
        body = bytes((1, len(data) + 2, error)) + data
        self.pending = b"\xff\xff" + body + bytes((~sum(body) & 255,))
        return len(request)

    def read(self, size):
        result, self.pending = self.pending[:size], self.pending[size:]
        return result


@pytest.fixture
def station(monkeypatch, tmp_path):
    port = MemoryPort()
    serial = Mock(return_value=port)
    monkeypatch.setitem(sys.modules, "serial", SimpleNamespace(Serial=serial))
    monkeypatch.setattr(grippers, "_SETTLE", 0)
    # 虚拟手柄周期，串口执行线程和 CAN 帧龄仍用真实时间。
    clock = SimpleNamespace(now=0.0, period=0.05)
    monkeypatch.setattr(
        grippers, "time", SimpleNamespace(time=time.time, monotonic=lambda: clock.now)
    )
    monkeypatch.setattr(agx, "time", grippers.time)
    path = tmp_path / "gripper.json"
    path.write_bytes(_CONFIG.read_bytes())
    path.chmod(0o600)
    monkeypatch.setenv("VLA_GRIPPER_CONFIG", str(path))

    msg = SimpleNamespace(mode="angle", value=56.49, force=0.15, status_code=0x40)
    sdk = Mock()
    sdk.is_connected.return_value = True
    sdk.has_comm_error.return_value = False
    sdk.init_effector.return_value = sdk

    def frame():
        clock.now += clock.period
        return SimpleNamespace(msg=msg, timestamp=time.time())

    sdk.get_gripper_status.side_effect = frame
    sdk.create_master_gripper = Mock(side_effect=lambda check: AgxGripper(sdk, check))
    rig = SimpleNamespace(
        path=path, msg=msg, sdk=sdk, port=port, pair=None, clock=clock
    )

    def connect():
        rig.pair = grippers.create_gripper_pair(sdk, lambda: None)
        serial.assert_not_called()
        rig.pair.open()
        serial.assert_called_once()
        assert port.port == json.loads(path.read_bytes())["port"]
        return rig.pair

    rig.connect = connect
    try:
        yield rig
    finally:
        if rig.pair is not None:
            rig.pair.close()
        assert not port.is_open


def _until(pair, done):
    deadline = time.monotonic() + 2
    while time.monotonic() < deadline:
        sample = pair.step()
        if done(sample):
            return sample
        time.sleep(0.005)
    pytest.fail("未在截止时间内收到预期反馈")


_OPEN = struct.pack("<BBHHH", 41, 20, _OPEN_GOAL, 0, 400)
_GRIP = struct.pack("<BBHHH", 41, 20, _GRIP_GOAL, 0, 400)
_DISABLE = bytes((40, 0))


def test_trigger_on_real_driver_and_protocol(station):
    rig = station
    rig.port.reg[48] = 150
    pair = rig.connect()
    sample = _until(pair, lambda s: pair.ready and s["follower_count"] == _OPEN_GOAL)
    assert sample["grip_requested"] is False and sample["follower_opening"] == 1
    assert sample["follower_mm"] == pytest.approx(_OPEN_MM)
    writes = rig.port.writes
    assert bytes((48, 200, 0)) in writes
    assert bytes((41, 20)) in writes and struct.pack("<BH", 46, 400) in writes
    assert writes[-1] == _OPEN
    assert rig.sdk.move_gripper_deg.called
    rig.sdk.move_gripper_deg.assert_called_with(63.985, force=0.3)

    # 模拟手柄逐渐捏紧，闭合反馈停在物体处。意图、命令和实测须分开保存。
    for angle in (40, 30, 22):
        rig.msg.value = angle
        assert pair.step()["grip_requested"] is False
    rig.msg.value = 19.5
    sample = _until(pair, lambda s: s["follower_count"] == _CONTACT)
    assert sample["master_deg"] == 19.5 and sample["grip_requested"] is True
    assert sample["follower_goal"] == _GRIP_GOAL and sample["follower_load"] == 200
    assert sample["follower_opening"] == pytest.approx(7 / (_OPEN_GOAL - _CLOSED))
    assert sample["follower_mm"] == pytest.approx(7 * 178 / (_MAX_OPEN - _CLOSED))
    assert sample["follower_current_raw"] == -47

    for angle in (17, 19.5, 21, 24.25):
        rig.msg.value = angle
        assert pair.step()["grip_requested"] is True
    rig.msg.value = 24.26
    sample = _until(pair, lambda s: s["follower_count"] == _OPEN_GOAL)
    assert sample["grip_requested"] is False and sample["follower_load"] == 0
    assert writes[writes.index(_OPEN) :] == [_OPEN, _GRIP, _DISABLE, _OPEN]
    assert [w for w in writes if w[0] == 48] == [bytes((48, 200, 0))]


def test_changing_open_width_reuses_measured_endpoints(station):
    config = json.loads(station.path.read_bytes())
    config["calibration"]["target_open_mm"] = 89
    station.path.write_text(json.dumps(config))
    pair = station.connect()
    sample = _until(pair, lambda _: pair.ready)
    # 89 mm 对应机械行程中点。只改变张开距离，速度与加速度保持原值。
    assert station.port.writes[-1] == struct.pack("<BBHHH", 41, 20, 813, 0, 400)
    assert sample["follower_count"] == 813
    assert sample["follower_opening"] == 1
    assert sample["follower_mm"] == 89


def test_observe_without_calibration_does_not_write(station):
    config = json.loads(station.path.read_bytes())
    station.path.write_text(
        json.dumps({"mode": "observe", "port": config["port"], "servo_id": 1})
    )
    pair = station.connect()
    station.msg.value = 17
    sample = _until(pair, lambda s: s["follower_count"] == 2278)
    assert sample["master_deg"] == 17
    assert sample["follower_opening"] is None and sample["follower_mm"] is None
    pair.close()
    assert not station.port.writes
    station.sdk.move_gripper_deg.assert_not_called()


@pytest.mark.parametrize("fault", ["grip_error", "blocked_open"])
def test_failed_motion_is_not_replayed(station, fault):
    pair = station.connect()
    _until(pair, lambda s: pair.ready)
    station.port.reject_grip = fault == "grip_error"
    station.msg.value = 18
    if fault == "blocked_open":
        _until(pair, lambda s: s["follower_count"] == _CONTACT)
        station.port.obstruct_open = True
        station.msg.value = 30
    with pytest.raises(RuntimeError):
        _until(pair, lambda s: False)
    writes = station.port.writes
    assert writes.count(_GRIP) == 1
    assert writes.count(_OPEN) == (2 if fault == "blocked_open" else 1)
    if fault == "blocked_open":
        assert writes[-1] == _DISABLE and not station.port.reg[40]


@pytest.mark.parametrize(
    ("address", "value", "message"),
    [
        (3, 8, "型号"),
        (5, 2, "ID"),
        (31, 1, "标定"),
        (33, 3, "位置模式"),
        (62, 131, "电压"),
        (64, 1, "待执行"),
        (65, 0x24, "故障"),
    ],
)
def test_invalid_servo_snapshot_prevents_takeover(station, address, value, message):
    station.port.reg[address] = value
    with pytest.raises(RuntimeError, match=message):
        station.connect()
    assert not station.port.writes
    station.sdk.move_gripper_deg.assert_not_called()


@pytest.mark.parametrize("fault", ["missing", "stale", "disconnected"])
def test_lost_trigger_is_not_a_release(station, fault):
    pair = station.connect()
    _until(pair, lambda s: pair.ready)
    station.msg.value = 16
    _until(pair, lambda s: s["follower_count"] == _CONTACT)
    before = station.port.writes.copy()
    if fault == "missing":
        station.sdk.get_gripper_status.side_effect = lambda: None
    elif fault == "stale":
        station.msg.value = 56.49
        station.sdk.get_gripper_status.side_effect = lambda: SimpleNamespace(
            msg=station.msg, timestamp=time.time() - 0.2
        )
    else:
        station.sdk.is_connected.return_value = False
    with pytest.raises(RuntimeError, match="主夹爪"):
        pair.step()
    assert not pair.ready and not station.port.is_open
    assert station.port.writes == before and station.port.reg[40] == 1
