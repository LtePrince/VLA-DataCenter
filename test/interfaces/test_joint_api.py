"""只给 SDK 解析器提供合成反馈，测试总线没有发送接口。"""

import math
import os
import struct
import sys
import time
from unittest.mock import MagicMock, Mock

import pytest
from fastapi.testclient import TestClient

from vla_datacenter.api.app import create_app
from vla_datacenter.drivers.arm.control import control_lock


def test_sdk_only_required_for_joint_requests(monkeypatch, tmp_path):
    monkeypatch.setitem(sys.modules, "can", None)
    monkeypatch.setenv("STELLAR_LOCK_DIR", str(tmp_path))
    with TestClient(create_app()) as client:
        assert client.get("/health").status_code == 200
        assert client.get("/openapi.json").status_code == 200
        assert client.get("/api/arms/can0/joints").status_code == 422
        response = client.get("/api/arms/left/joints")
        assert response.status_code == 503
        assert "pyAgxArm" in response.json()["detail"]
        assert client.get("/health").status_code == 200


@pytest.fixture
def reader(monkeypatch, tmp_path):
    can = pytest.importorskip("can")
    bus = MagicMock(spec_set=["__enter__", "__exit__", "recv"])
    bus.__enter__.return_value = bus
    frames = []
    bus.recv.side_effect = lambda timeout: frames.pop(0) if frames else None
    factory = Mock(return_value=bus)
    monkeypatch.setattr(can, "Bus", factory)
    monkeypatch.setattr(can.interface, "Bus", factory)
    monkeypatch.setenv("STELLAR_LOCK_DIR", str(tmp_path))
    pytest.importorskip("pyAgxArm")

    def emit(identifier, data, *, age=0, **flags):
        frames.append(
            can.Message(
                arbitration_id=identifier,
                data=data,
                is_extended_id=False,
                timestamp=time.time() - age,
                **flags,
            )
        )

    with TestClient(create_app()) as client:
        factory.assert_not_called()
        yield client, factory, emit


def _angles(emit):
    for identifier, degrees in zip(
        (0x2A5, 0x2A6, 0x2A7, 0x2A9), (1, 3, 5, 7), strict=True
    ):
        emit(identifier, struct.pack(">ii", degrees * 1000, -(degrees + 1) * 1000))


@pytest.mark.parametrize(("side", "sdk_profile"), [("left", "v121"), ("right", "v111")])
def test_read_joints_during_control(reader, side, sdk_profile, monkeypatch):
    from pyAgxArm.protocols.can_protocol.drivers.nero.versions import v111, v121

    driver = {"v111": v111.Driver, "v121": v121.Driver}[sdk_profile]
    parser = Mock(wraps=driver._Parser)
    monkeypatch.setattr(driver, "_Parser", parser)
    client, factory, emit = reader
    channel = f"can_nero_{side}"
    with control_lock(channel):
        emit(0x2A1, bytes.fromhex("01 00 06 00 00 00 00 00"))
        for j in range(1, 8):
            emit(0x250 + j, struct.pack(">hhi", -100 * j, -200, 0))
            emit(0x260 + j, bytes([0, 0, 0, 0, 0, 0x40 if j != 2 else 0, 0, 0]))
        _angles(emit)
        response = client.get(f"/api/arms/{side}/joints")
    assert response.status_code == 200
    assert response.headers["cache-control"] == "no-store"
    parser.assert_called_once()
    factory.assert_called_once()
    assert factory.call_args.kwargs["channel"] == channel
    factory.return_value.__exit__.assert_called_once()
    data = response.json()
    assert (data["channel"], data["side"]) == (channel, side)
    assert data["lock_held"] is True and data["lock_pid"] == os.getpid()
    assert (data["control_mode"], data["mode_feedback"]) == ("CAN_CTRL", "MOVE_MIT")
    assert data["arm_status"] == "NORMAL" and data["error_code"] == 0
    assert data["timestamp"] <= time.time() and 0 <= data["age_ms"] <= 150
    assert len(data["joints"]) == 7
    for i, joint in enumerate(data["joints"], 1):
        assert joint["index"] == i
        degrees = i if i % 2 else -i
        assert joint["position_rad"] == pytest.approx(math.radians(degrees))
        assert joint["velocity_rad_s"] == pytest.approx(-i / 10)
        assert joint["torque_nm"] < 0
        assert joint["enabled"] is (i != 2)

    # 锁文件保留旧 PID，解锁后不能继续把它显示成持锁人。
    _angles(emit)
    released = client.get(f"/api/arms/{side}/joints").json()
    assert released["lock_held"] is False and released["lock_pid"] is None


@pytest.mark.parametrize(
    ("side", "source", "mode", "control", "issue"),
    [
        ("left", 3, 6, "ETHERNET_CONTROL_MODE", "CAN"),
        ("left", 3, 1, "ETHERNET_CONTROL_MODE", "CAN"),
        ("left", 1, 1, "CAN_CTRL", None),
        ("left", 1, 6, "CAN_CTRL", None),
        ("left", 1, 2, "CAN_CTRL", "MOVE_J 或 MOVE_MIT"),
        ("right", 1, 1, "CAN_CTRL", "MOVE_MIT"),
        ("right", 1, 6, "CAN_CTRL", None),
    ],
)
def test_startup_issue_keeps_raw_feedback(reader, side, source, mode, control, issue):
    client, _, emit = reader
    emit(0x2A1, bytes([source, 0, mode, 0, 1, 0, 0, 0]))
    for i in range(1, 8):
        emit(0x260 + i, bytes([0, 0, 0, 0, 0, 0x40, 0, 0]))
    _angles(emit)
    data = client.get(f"/api/arms/{side}/joints").json()
    assert data["control_mode"] == control
    assert data["mode_feedback"] == {1: "MOVE_J", 2: "MOVE_L", 6: "MOVE_MIT"}[mode]
    assert data["motion_status"] == "REACH_TARGET_POS_FAILED"
    if issue is None:
        assert data["startup_issue"] is None
    else:
        assert issue in data["startup_issue"]


def test_left_v121_reports_observed_move_j(reader):
    client, _, emit = reader
    # 旧程序跟随时实测的左臂状态帧。按反馈值展示，不能将指令模式当作确认。
    emit(0x2A1, bytes.fromhex("01 00 01 00 00 00 00 00"))
    _angles(emit)
    data = client.get("/api/arms/left/joints").json()
    assert (data["control_mode"], data["mode_feedback"]) == ("CAN_CTRL", "MOVE_J")


def test_optional_feedback_not_fabricated(reader, tmp_path):
    client, _, emit = reader
    emit(0x2A1, bytes(8), age=0.3)
    emit(0x251, bytes(8), is_rx=False)
    emit(0x261, bytes(8), is_error_frame=True)
    _angles(emit)
    response = client.get("/api/arms/left/joints")
    assert response.status_code == 200
    data = response.json()
    assert data["control_mode"] is None and data["error_code"] is None
    assert data["position_m"] is None and data["orientation_rad"] is None
    for joint in data["joints"]:
        for field in (
            "velocity_rad_s",
            "torque_nm",
            "enabled",
            "bus_voltage_v",
            "driver_temp_c",
            "motor_temp_c",
            "bus_current_ma",
            "motor_current_ma",
            "flags",
        ):
            assert joint[field] is None
    assert not list(tmp_path.iterdir())


def test_joint_electrical_units_and_diagnostic_bits(reader):
    client, _, emit = reader
    # 每个关节恰好一个诊断位为真，bit 6 单独表示使能。
    bits = {
        0: "voltage_low",
        1: "motor_overheat",
        2: "overcurrent",
        3: "driver_overheat",
        4: "collision",
        5: "driver_error",
        7: "stall",
    }
    for i, bit in enumerate(bits, 1):
        flags = (1 << bit) | (0x40 if i != 7 else 0)
        emit(
            0x260 + i, struct.pack(">HhbBH", 240 - i, 44 - i, 36 - i, flags, 40000 + i)
        )
        emit(0x250 + i, struct.pack(">hhi", 0, -1900 - i, 0))
    _angles(emit)
    joints = client.get("/api/arms/left/joints").json()["joints"]
    for i, (joint, active) in enumerate(zip(joints, bits.values(), strict=True), 1):
        assert joint["bus_voltage_v"] == (240 - i) / 10
        assert joint["driver_temp_c"] == 44 - i
        assert joint["motor_temp_c"] == 36 - i
        assert joint["bus_current_ma"] == 40000 + i
        assert joint["motor_current_ma"] == -1900 - i
        assert joint["enabled"] is (i != 7)
        assert joint["flags"] == {name: name == active for name in bits.values()}


def test_electrical_feedback_groups_are_independent(reader):
    client, _, emit = reader
    emit(0x251, struct.pack(">hhi", 0, 276, 0))
    emit(0x261, bytes(8), age=0.3)
    emit(0x262, struct.pack(">HhbBH", 238, -2, -1, 0x40, 0))
    emit(0x252, bytes(8), age=0.3)
    _angles(emit)
    first, second, *_ = client.get("/api/arms/right/joints").json()["joints"]
    assert first["motor_current_ma"] == 276
    assert first["bus_current_ma"] is None and first["flags"] is None
    assert second["motor_current_ma"] is None and second["bus_current_ma"] == 0
    assert second["driver_temp_c"] == -2 and second["motor_temp_c"] == -1
    assert second["enabled"] is True and not any(second["flags"].values())


def test_flange_pose_units_and_order(reader):
    client, factory, emit = reader
    _angles(emit)
    # 法兰位置为微米，姿态为千分之一度。按不同于 CAN ID 的顺序到达。
    emit(0x2A4, struct.pack(">ii", -29_454, 87_392))
    emit(0x2A2, struct.pack(">ii", -11_343, -55_112))
    emit(0x2A3, struct.pack(">ii", 467_377, -87_015))
    data = client.get("/api/arms/left/joints").json()
    filters = factory.call_args.kwargs["can_filters"]
    assert {0x2A2, 0x2A3, 0x2A4} <= {f["can_id"] for f in filters}
    assert data["position_m"] == pytest.approx([-0.011343, -0.055112, 0.467377])
    assert data["orientation_rad"] == pytest.approx(
        [math.radians(deg) for deg in (-87.015, -29.454, 87.392)]
    )

    # 下一次只收到关节角度，不能沿用上一次的法兰位姿。
    _angles(emit)
    data = client.get("/api/arms/left/joints").json()
    assert data["position_m"] is None and data["orientation_rad"] is None


@pytest.mark.parametrize("fault", ["missing_xy", "short_zrx", "stale_ryrz", "pitch"])
def test_incomplete_or_invalid_pose_preserves_joints(reader, fault):
    client, _, emit = reader
    if fault != "missing_xy":
        emit(0x2A2, bytes(8))
    emit(0x2A3, bytes(4 if fault == "short_zrx" else 8))
    pitch = 90_001 if fault == "pitch" else 0
    emit(0x2A4, struct.pack(">ii", pitch, 0), age=0.3 if fault == "stale_ryrz" else 0)
    _angles(emit)
    response = client.get("/api/arms/right/joints")
    assert response.status_code == 200
    data = response.json()
    assert len(data["joints"]) == 7
    assert data["position_m"] is None and data["orientation_rad"] is None


def test_released_lock_is_not_reported_as_held(reader):
    client, _, emit = reader
    with control_lock("can_nero_left"):
        pass  # 锁文件仍有 PID，但进程已经释放锁。
    _angles(emit)
    data = client.get("/api/arms/left/joints").json()
    assert data["lock_held"] is False and data["lock_pid"] is None


@pytest.mark.parametrize("fault", ["missing", "short", "stale", "bus"])
def test_unavailable_joints(reader, fault):
    client, factory, emit = reader
    if fault == "bus":
        factory.side_effect = OSError("CAN down")
    elif fault == "short":
        emit(0x2A5, bytes(4))
    elif fault == "stale":
        emit(0x2A5, bytes(8), age=0.3)
    for identifier in (0x2A6, 0x2A7, 0x2A9):
        emit(identifier, bytes(8))
    response = client.get("/api/arms/right/joints")
    assert response.status_code == 503
    assert response.headers["cache-control"] == "no-store"
    assert response.json()["detail"]
    if fault != "bus":
        factory.return_value.__exit__.assert_called_once()


def test_reject_arbitrary_channel_and_writes(reader):
    client, factory, _ = reader
    assert client.get("/api/arms/can0/joints").status_code == 422
    assert client.post("/api/arms/left/joints").status_code == 405
    factory.assert_not_called()
