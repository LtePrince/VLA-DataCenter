"""用固定串口帧验证 ST3215 收发协议，不连接设备。"""

from contextlib import nullcontext
from io import BytesIO
from unittest.mock import Mock

import pytest

from vla_datacenter.utils.communication import SerialLink
from vla_datacenter.utils.protocol import ST3215Protocol, st3215_protocol

_PING = bytes.fromhex("ff ff 07 02 01 f5")
_READ_LIMIT = bytes.fromhex("ff ff 07 04 02 30 02 c0")
_LIMIT_REPLY = bytes.fromhex("ff ff 07 04 00 c8 00 2c")
_MOVE = bytes.fromhex("ff ff 07 0a 03 29 64 d2 08 00 00 b8 0b c1")
_MOTION_DATA = bytes.fromhex("64 d2 08 00 00 b8 0b")
_ACK = bytes.fromhex("ff ff 07 02 00 f6")


def _link(response):
    stream = BytesIO(response)
    link = Mock(spec=SerialLink, in_waiting=0, deadlines=[])

    def read_exactly(size, deadline):
        link.deadlines.append(deadline)
        data = stream.read(size)
        if len(data) != size:
            raise TimeoutError
        return data

    link.transaction.side_effect = nullcontext
    link.write.side_effect = len
    link.read_exactly.side_effect = read_exactly
    return link


@pytest.mark.parametrize("echo", [False, True])
@pytest.mark.parametrize(
    ("method", "args", "packet", "reply", "expected"),
    [
        (ST3215Protocol.ping, (), _PING, _ACK, None),
        (
            ST3215Protocol.read_registers,
            (48, 2),
            _READ_LIMIT,
            _LIMIT_REPLY,
            b"\xc8\x00",
        ),
        (ST3215Protocol.write_registers, (41, _MOTION_DATA), _MOVE, _ACK, None),
        (
            ST3215Protocol.write_registers,
            (40, b"\x01"),
            bytes.fromhex("ff ff 07 04 03 28 01 c8"),
            _ACK,
            None,
        ),
        (
            ST3215Protocol.write_registers,
            (40, b"\x00"),
            bytes.fromhex("ff ff 07 04 03 28 00 c9"),
            _ACK,
            None,
        ),
        (
            ST3215Protocol.read_registers,
            (3, 68),
            bytes.fromhex("ff ff 07 04 02 03 44 ab"),
            bytes.fromhex("ff ff 07 46 00") + bytes(68) + b"\xb2",
            bytes(68),
        ),
    ],
)
def test_exchange(method, args, packet, reply, expected, echo):
    link = _link(packet + reply if echo else reply)
    result = method(ST3215Protocol(link), 7, *args)
    link.transaction.assert_called_once_with()
    link.write.assert_called_once_with(packet)
    assert result == expected
    assert len(set(link.deadlines)) == 1  # 回显和应答共用截止时间


@pytest.mark.parametrize(
    ("options", "timeout"), [({}, 0.010), ({"timeout": 0.025}, 0.025)]
)
def test_response_deadline_starts_after_write(monkeypatch, options, timeout):
    clock = Mock()
    clock.monotonic.return_value = 10.0
    monkeypatch.setattr(st3215_protocol, "time", clock)
    link = _link(_READ_LIMIT + _LIMIT_REPLY)

    def write(packet):
        clock.monotonic.return_value += 0.004
        return len(packet)

    link.write.side_effect = write
    assert ST3215Protocol(link, **options).read_registers(7, 48, 2) == b"\xc8\x00"
    assert link.deadlines == pytest.approx([10.004 + timeout] * 2)


def test_largest_frames_reaching_last_register():
    link = _link(bytes.fromhex("ff ff fd ff 00") + bytes(253) + b"\x03")
    assert ST3215Protocol(link).read_registers(253, 3, 253) == bytes(253)
    link.write.assert_called_once_with(bytes.fromhex("ff ff fd 04 02 03 fd fc"))

    link = _link(bytes.fromhex("ff ff 00 02 00 fd"))
    ST3215Protocol(link).write_registers(0, 4, bytes(252))
    link.write.assert_called_once_with(
        bytes.fromhex("ff ff 00 ff 03 04") + bytes(252) + b"\xf9"
    )


@pytest.mark.parametrize(
    ("method", "args"),
    [
        (ST3215Protocol.ping, (-1,)),
        (ST3215Protocol.ping, (255,)),
        (ST3215Protocol.read_registers, (254, 48, 2)),
        (ST3215Protocol.read_registers, (7, -1, 2)),
        (ST3215Protocol.read_registers, (7, 0, 0)),
        (ST3215Protocol.read_registers, (7, 0, 254)),
        (ST3215Protocol.read_registers, (7, 255, 2)),
        (ST3215Protocol.write_registers, (254, 40, b"\x01")),
        (ST3215Protocol.write_registers, (7, 256, b"\x00")),
        (ST3215Protocol.write_registers, (7, 40, b"")),
        (ST3215Protocol.write_registers, (7, 0, bytes(253))),
        (ST3215Protocol.write_registers, (7, 255, bytes(2))),
    ],
)
def test_invalid_request_never_writes(method, args):
    link = _link(b"")
    with pytest.raises(ValueError):
        method(ST3215Protocol(link), *args)
    link.write.assert_not_called()


@pytest.mark.parametrize(
    ("reply", "error"),
    [
        (b"", TimeoutError),  # 丢应答
        (_ACK[:-1], TimeoutError),
        (b"\x00" + _ACK[1:], RuntimeError),
        (bytes.fromhex("ff ff 08 02 00 f5"), RuntimeError),  # 其他舵机
        (bytes.fromhex("ff ff 07 03 00 f5"), RuntimeError),  # 长度错误
        (bytes.fromhex("ff ff 07 02 04 f2"), RuntimeError),  # 舵机报警
        (_ACK[:-1] + b"\x00", RuntimeError),
        (_MOVE, TimeoutError),  # 仅回显
        (_MOVE[:-1] + b"\x00" + _ACK, RuntimeError),  # 损坏的回显后有正确应答
    ],
)
def test_bad_response_never_resends_motion(reply, error):
    link = _link(reply)
    with pytest.raises(error):
        ST3215Protocol(link).write_registers(7, 41, _MOTION_DATA)
    link.write.assert_called_once_with(_MOVE)


def test_pending_input_blocks_write_before_callback():
    link = _link(_ACK)
    link.in_waiting = 1
    mark = Mock()
    with pytest.raises(RuntimeError):
        ST3215Protocol(link).write_registers(7, 41, _MOTION_DATA, before_write=mark)
    mark.assert_not_called()
    link.write.assert_not_called()
    link.reset_input_buffer.assert_not_called()


def test_failed_callback_blocks_write():
    link = _link(_ACK)
    mark = Mock(side_effect=RuntimeError("取消"))
    with pytest.raises(RuntimeError, match="取消"):
        ST3215Protocol(link).write_registers(7, 41, _MOTION_DATA, before_write=mark)
    link.write.assert_not_called()


def test_short_write_is_marked_without_retry_or_read():
    link = _link(_ACK)
    mark = Mock(side_effect=link.write.assert_not_called)
    link.write.side_effect = OSError("串口写入不完整")
    with pytest.raises(OSError):
        ST3215Protocol(link).write_registers(7, 41, _MOTION_DATA, before_write=mark)
    mark.assert_called_once_with()
    link.write.assert_called_once_with(_MOVE)
    link.read_exactly.assert_not_called()
