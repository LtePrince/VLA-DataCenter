"""真实 SDK 编码、内存 CAN 与可控时钟。禁止连接现场设备。"""

from unittest.mock import Mock

import pytest

from vla_datacenter.configs import ArmConfig
from vla_datacenter.drivers.arm import ArmNotReady, mode


@pytest.fixture
def line(monkeypatch):
    can = pytest.importorskip("can")
    pytest.importorskip("pyAgxArm")
    now = 1000.0
    bus = Mock()
    factory = Mock()
    factory.return_value = bus
    bus.__enter__ = Mock(return_value=bus)
    bus.__exit__ = Mock(return_value=False)
    monkeypatch.setattr(can, "Bus", factory)
    monkeypatch.setattr(mode, "time", Mock(time=lambda: now, monotonic=lambda: now))
    bus.version = 23
    bus.sent = []
    bus.responses = [b"\x01\0\x06\0\x01\0\0\0"] * 20
    bus.verify = Mock()
    bus.version_age = 0
    bus.response_age = 0
    bus.period = 0.010
    bus.fail_request = False

    def send(frame, timeout):
        assert 0 < timeout <= 0.01
        assert not frame.is_extended_id and not frame.is_fd
        assert not frame.is_remote_frame and not frame.is_error_frame
        if frame.arbitration_id == 0x151:
            bus.verify.assert_called_once_with()
            if bus.fail_request:
                raise OSError("TX failed")
        bus.sent.append((frame.arbitration_id, bytes(frame.data)))

    def recv(timeout):
        nonlocal now
        if bus.sent[-1][0] == 0x4AF:
            if bus.version is None:
                return None
            now += 0.001
            data = bytes(6) + bytes((1, bus.version))
            identifier = 0x4AF
            ts = now - bus.version_age
        else:
            if not bus.responses or timeout < bus.period:
                now += timeout
                return None
            now += bus.period
            data = bus.responses.pop(0)
            identifier = 0x2A1
            ts = now - bus.response_age
        return can.Message(
            arbitration_id=identifier, timestamp=ts, data=data, is_extended_id=False
        )

    bus.send.side_effect = send
    bus.recv.side_effect = recv
    bus.factory_open = factory
    return bus


def _send(line, *, firmware="1.23", source="CAN_CTRL", motion="MOVE_MIT", speed=37):
    mode.send_mode(
        ArmConfig("can_test", firmware),
        control_mode=source,
        mode_feedback=motion,
        speed_percent=speed,
        verify=line.verify,
    )


@pytest.mark.parametrize("minor", [11, 23])
@pytest.mark.parametrize("source,code", [("CAN_CTRL", 1), ("ETHERNET_CONTROL_MODE", 3)])
@pytest.mark.parametrize("motion,move,flag", [("MOVE_J", 1, 0), ("MOVE_MIT", 6, 0xAD)])
def test_one_request_after_query_and_verification(
    line, minor, source, code, motion, move, flag
):
    line.version = minor
    line.responses = [bytes((4 - code, 0, 1, 0, 0, 0, 0, 0))]
    line.responses += [bytes((code, 0, move, 0, int(move == 6), 0, 0, 0))] * 20
    _send(line, firmware=f"1.{minor}", source=source, motion=motion)
    assert line.sent == [
        (0x4AF, b"\x01"),
        (0x151, bytes((code, move, 37, flag, 0, 0, 0, 0))),
    ]
    line.verify.assert_called_once_with()
    assert line.factory_open.call_args.kwargs["channel"] == "can_test"
    assert line.factory_open.call_args.kwargs["ignore_config"] is True
    line.__exit__.assert_called_once()


@pytest.mark.parametrize(
    "kwargs",
    [
        {"firmware": "1.22"},
        {"source": "WEB_MODE"},
        {"motion": "MOVE_JS"},
        {"speed": 0},
        {"speed": 101},
        {"speed": 2.5},
        {"speed": True},
    ],
)
def test_invalid_request_cannot_open_bus(line, kwargs):
    with pytest.raises(ArmNotReady):
        _send(line, **kwargs)
    line.factory_open.assert_not_called()


@pytest.mark.parametrize("version,age", [(None, 0), (22, 0), (23, 1), (23, -1)])
def test_version_must_be_new_and_exact(line, version, age):
    line.version = version
    line.version_age = age
    with pytest.raises(ArmNotReady, match="固件"):
        _send(line)
    line.verify.assert_not_called()
    assert line.sent == [(0x4AF, b"\x01")]


def test_final_verification_can_veto(line):
    line.verify.side_effect = ArmNotReady("控制锁异常")
    with pytest.raises(ArmNotReady, match="控制锁"):
        _send(line)
    assert line.sent == [(0x4AF, b"\x01")]
    line.__exit__.assert_called_once()


def test_refuse_unexpected_sdk_encoding(line, monkeypatch):
    parser = mode.create_parser("v121")
    pack = parser.pack

    def incorrect(message):
        frame = pack(message)
        if frame.arbitration_id == 0x151:
            frame.data[6] = 1
        return frame

    monkeypatch.setattr(parser, "pack", incorrect)
    monkeypatch.setattr(mode, "create_parser", lambda _: parser)
    with pytest.raises(ArmNotReady, match="编码异常"):
        _send(line)
    line.factory_open.assert_not_called()


@pytest.mark.parametrize(
    "payload",
    [
        "03 00 06 00 00 00 00 00",  # 已匹配后控制来源回退
        "01 00 01 00 00 00 00 00",  # 已匹配后运动模式回退
        "01 02 06 00 00 00 00 00",
        "01 00 06 01 00 00 00 00",
        "01 00 06 00 00 00 00 01",
        "01 00 06 00 00 00 01 00",
        "01 00 06 00",
    ],
)
def test_even_late_fault_or_rollback_is_rejected_without_retry(line, payload):
    line.responses[10] = bytes.fromhex(payload)
    with pytest.raises(ArmNotReady):
        _send(line)
    assert len(line.sent) == 2
    line.__exit__.assert_called_once()


@pytest.mark.parametrize(
    "size,period,age",
    [
        (0, 0.01, 0),
        (2, 0.01, 0),
        (6, 0.01, 0),
        (20, 0.06, 0),
        (20, 0.01, 2),
        (20, 0.01, -2),
    ],
)
def test_reject_missing_brief_stale_or_future_feedback(line, size, period, age):
    line.responses = line.responses[:size]
    line.response_age = age
    line.period = period
    with pytest.raises(ArmNotReady):
        _send(line)
    assert len(line.sent) == 2


def test_mode_request_failure_never_retried(line):
    line.fail_request = True
    with pytest.raises(ArmNotReady, match="请求失败"):
        _send(line)
    assert line.send.call_count == 2
    line.__exit__.assert_called_once()


def test_move_j_requires_arrival(line):
    line.responses = [bytes.fromhex("01 00 01 00 01 00 00 00")] * 20
    with pytest.raises(ArmNotReady, match="尚未到位"):
        _send(line, motion="MOVE_J")
    assert len(line.sent) == 2


@pytest.mark.parametrize("firmware", ["1.11", "1.23"])
def test_reset_only_sends_sdk_reset_frame_once(line, firmware):
    from pyAgxArm.protocols.can_protocol.drivers.nero.versions import v111, v121

    config = ArmConfig("can_test", firmware)
    sdk = {"1.11": v111, "1.23": v121}[firmware]
    # 用真实 SDK 的 reset() 生成对照报文，不实例化或连接硬件。
    robot = Mock()
    sdk.Driver.reset(robot)
    robot._send_msg.assert_called_once()
    expected = mode.create_parser(config.sdk_profile).pack(
        robot._send_msg.call_args.args[0]
    )
    line.verify.side_effect = lambda: line.send.assert_not_called()
    mode.send_reset(config, verify=line.verify)
    assert line.sent == [(0x150, bytes.fromhex("02 00 00 00 00 00 00 00"))]
    assert line.sent == [(expected.arbitration_id, bytes(expected.data))]
    assert line.factory_open.call_args.kwargs["channel"] == "can_test"
    assert line.factory_open.call_args.kwargs["ignore_config"] is True
    line.verify.assert_called_once_with()
    line.recv.assert_not_called()
    line.__exit__.assert_called_once()


def test_reset_fails_closed_on_bad_encoding(line, monkeypatch):
    parser = mode.create_parser("v111")
    pack = parser.pack

    def wrong_command(message):
        frame = pack(message)
        frame.data[0] = 1
        return frame

    monkeypatch.setattr(parser, "pack", wrong_command)
    monkeypatch.setattr(mode, "create_parser", lambda _: parser)
    with pytest.raises(ArmNotReady, match="编码异常"):
        mode.send_reset(ArmConfig("can_test", "1.11"), verify=line.verify)
    line.factory_open.assert_not_called()


def test_reset_veto_at_send(line):
    line.verify.side_effect = ArmNotReady("控制锁异常")
    with pytest.raises(ArmNotReady, match="控制锁异常"):
        mode.send_reset(ArmConfig("can_test", "1.11"), verify=line.verify)
    line.send.assert_not_called()
    line.__exit__.assert_called_once()


def test_reset_failure_never_retried(line):
    import can

    line.send.side_effect = can.CanOperationError("TX failed")
    with pytest.raises(RuntimeError, match="发送结果未知"):
        mode.send_reset(ArmConfig("can_test", "1.11"), verify=line.verify)
    assert line.send.call_count == 1
    line.recv.assert_not_called()
    line.__exit__.assert_called_once()
