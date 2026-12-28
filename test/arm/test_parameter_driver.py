"""用模拟总线核对只读查询白名单和 NERO 的实际编解码。"""

import struct
import sys
import time
from collections import deque
from unittest.mock import MagicMock, Mock

import pytest

from vla_datacenter.drivers.arm import ParameterUnavailable
from vla_datacenter.drivers.arm.nero import parameters
from vla_datacenter.drivers.arm.nero.parameters import read_parameters
from vla_datacenter.types.arm import FlangeLimits, JointLimits
from vla_datacenter.utils.control_lock import control_lock


@pytest.fixture
def reader(monkeypatch, tmp_path):
    can = pytest.importorskip("can")
    bus = MagicMock(spec_set=["__enter__", "__exit__", "recv", "send"])
    bus.__enter__.return_value = bus
    factory = Mock(return_value=bus)
    monkeypatch.setattr(can, "Bus", factory)
    monkeypatch.setattr(can.interface, "Bus", factory)
    monkeypatch.setenv("STELLAR_LOCK_DIR", str(tmp_path))
    pytest.importorskip("pyAgxArm")
    queue = deque()
    bus.recv.side_effect = lambda timeout: queue.popleft() if queue else None

    def emit(identifier, data, *, age=0, extended=False, **flags):
        frame = can.Message(
            arbitration_id=identifier,
            data=data,
            is_extended_id=extended,
            timestamp=time.time() - age,
            **flags,
        )
        queue.append(frame)
        return frame.timestamp

    return factory, bus, emit


@pytest.mark.parametrize("sdk_profile", ["v111", "v112", "v120", "v121"])
def test_only_sdk_parameter_enquiries_and_decode_all(reader, sdk_profile):
    from pyAgxArm.protocols.can_protocol.drivers.nero.versions import v111, v112
    from pyAgxArm.protocols.can_protocol.msgs.nero.default import (
        ArmMsgParamEnquiryAndConfig,
        ArmMsgSearchMotorMaxAngleSpdAccLimit,
    )
    from pyAgxArm.utiles.fps import FPSManager

    factory, bus, emit = reader
    version = v111 if sdk_profile == "v111" else v112
    parser = version.Parser(FPSManager())
    expected = [
        parser.pack(ArmMsgSearchMotorMaxAngleSpdAccLimit(axis, kind))
        for axis in range(1, 8)
        for kind in (1, 2)
    ] + [parser.pack(ArmMsgParamEnquiryAndConfig(kind)) for kind in (1, 2)]
    timestamps = []

    def respond(frame, timeout):
        assert 0 < timeout <= 0.01
        assert not frame.is_extended_id and not frame.is_remote_frame
        assert not frame.is_fd and not frame.is_error_frame and frame.dlc == 8
        if frame.arbitration_id == 0x472:
            axis, kind = frame.data[:2]
            if kind == 1:
                data = struct.pack(">BhhHx", axis, 1230, -580, 314 + axis)
                timestamps.append(emit(0x473, data))
            else:
                data = struct.pack(">BH5x", axis, 5000 + axis)
                timestamps.append(emit(0x47C, data))
        elif frame.data[0] == 1:
            timestamps.append(emit(0x478, struct.pack(">4H", 1000, 600, 1500, 4000)))
        else:
            timestamps.append(emit(0x47B, bytes(range(8))))

    bus.send.side_effect = respond
    with control_lock("can_test"):
        data = read_parameters("can_test", sdk_profile)
    factory.assert_called_once()
    assert factory.call_args.kwargs["channel"] == "can_test"
    assert factory.call_args.kwargs["ignore_config"] is True
    filters = factory.call_args.kwargs["can_filters"]
    assert {f["can_id"] for f in filters} == {0x473, 0x47C, 0x478, 0x47B}
    sent = [call.args[0] for call in bus.send.call_args_list]
    assert [(f.arbitration_id, f.data) for f in sent] == [
        (f.arbitration_id, f.data) for f in expected
    ]
    assert all(f.data[1:] == bytes.fromhex("00 00 00 03 00 00 00") for f in sent[-2:])
    assert data.timestamp == timestamps[-1]
    assert len(data.joints) == 7
    for i, joint in enumerate(data.joints, 1):
        assert joint.index == i
        assert (joint.max_angle_deg, joint.min_angle_deg) == (123, -58)
        assert joint.max_velocity_rad_s == pytest.approx((314 + i) / 100)
        assert joint.max_acceleration_rad_s2 == pytest.approx((5000 + i) / 1000)
        assert joint.collision_level == i - 1
    assert data.flange == FlangeLimits(1.0, 0.6, 1.5, 4.0)
    bus.__exit__.assert_called_once()


def test_late_partial_responses_cannot_fill_other_fields(reader):
    _, bus, emit = reader

    def respond(frame, timeout):
        if frame.arbitration_id == 0x477 and frame.data[0] == 2:
            emit(0x47C, struct.pack(">BH5x", 7, 4200))
            emit(0x473, struct.pack(">BhhHx", 1, 1550, -1550, 314))
            emit(0x47C, struct.pack(">BH5x", 7, 0))  # 重复应答

    bus.send.side_effect = respond
    data = read_parameters("can_test", "v111")
    assert data.joints[0] == JointLimits(1, 155, -155, 3.14, None, None)
    assert data.joints[1] == JointLimits(2, None, None, None, None, None)
    assert data.joints[6] == JointLimits(7, None, None, None, 4.2, None)
    assert data.flange == FlangeLimits(None, None, None, None)
    bus.send.side_effect = None
    with pytest.raises(ParameterUnavailable, match="未收到"):
        read_parameters("can_test", "v111")


def test_ignore_unrequested_stale_and_invalid_frames(reader):
    _, bus, emit = reader

    def respond(frame, timeout):
        if bus.send.call_count == 1:
            emit(0x478, bytes(8))  # 尚未查询末端
        if bus.send.call_count == 16:
            emit(0x473, bytes(8))
            emit(0x47C, bytes([8]) + bytes(7))
            emit(0x47B, bytes([9]) + bytes(7))
            emit(0x478, bytes(8), age=1)
            emit(0x478, bytes(8), age=-1)
            emit(0x478, bytes(8), is_rx=False)
            emit(0x478, bytes(8), extended=True)
            emit(0x478, bytes(8), is_fd=True)
            emit(0x478, bytes(8), is_error_frame=True)
            emit(0x478, bytes(7))
            emit(0x478, bytes(8), dlc=7)
            emit(0x478, bytes(8), is_remote_frame=True)
            emit(0x261, bytes(8))

    bus.send.side_effect = respond
    with pytest.raises(ParameterUnavailable, match="未收到"):
        read_parameters("can_test", "v111")
    bus.__exit__.assert_called_once()


def test_one_deadline_for_all_enquiries(reader, monkeypatch):
    _, bus, _ = reader
    clock = Mock()
    clock.monotonic.return_value = 0.0
    monkeypatch.setattr(parameters, "time", clock)

    def timeout_only(timeout):
        assert timeout > 0
        clock.monotonic.return_value += timeout

    bus.recv.side_effect = timeout_only
    with pytest.raises(ParameterUnavailable, match="未收到"):
        read_parameters("can_test", "v111")
    assert bus.send.call_count == 16
    assert clock.monotonic() == pytest.approx(1.0)


def test_send_error_closes_bus_without_retry(reader):
    _, bus, _ = reader
    bus.send.side_effect = OSError("CAN down")
    with pytest.raises(ParameterUnavailable, match="can_test"):
        read_parameters("can_test", "v111")
    bus.send.assert_called_once()
    bus.__exit__.assert_called_once()


def test_sdk_unavailable(monkeypatch):
    monkeypatch.setitem(sys.modules, "can", None)
    with pytest.raises(ParameterUnavailable, match="python-can"):
        read_parameters("can_test", "v111")


def test_unknown_profile_rejected_before_opening_bus(reader):
    factory, _, _ = reader
    with pytest.raises(ValueError, match="NERO"):
        read_parameters("can_test", "invalid")
    factory.assert_not_called()


def test_missing_v121_driver_does_not_fall_back(reader, monkeypatch):
    from pyAgxArm import AgxArmFactory

    factory, _, _ = reader
    monkeypatch.setattr(AgxArmFactory, "load_class", Mock(side_effect=KeyError))
    with pytest.raises(ParameterUnavailable, match="v121"):
        read_parameters("can_test", "v121")
    factory.assert_not_called()
