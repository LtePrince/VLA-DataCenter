"""真机脚本的离线边界检查，只使用模拟协议对象。"""

from unittest.mock import Mock, call

import pytest

from vla_datacenter.utils.protocol import ST3215Protocol

from . import probe_st3215_read as reader
from . import probe_st3215_torque as torque


def _registers():
    data = bytearray(71)
    data[3:6] = bytes.fromhex("09 0b 01")
    data[8] = 1
    data[48] = 200
    data[62:64] = bytes((122, 35))
    for address in (42, 56, 67):
        data[address : address + 2] = (2278).to_bytes(2, "little")
    return data


def test_dry_run_never_opens_a_device(monkeypatch):
    for module in (reader, torque):
        monkeypatch.setattr(module, "SerialLink", Mock(side_effect=AssertionError))
    assert reader.main([]) == 0
    for action in ("enable", "disable"):
        assert torque.main([action]) == 0
        with pytest.raises(SystemExit):
            torque.main([action, "--exec"])
    with pytest.raises(SystemExit):
        torque.main(["--execute"])


def test_read_only_never_writes():
    protocol = Mock(spec=ST3215Protocol)
    protocol.read_registers.return_value = bytes(_registers())
    result = reader.read_status(protocol, 1)
    assert result["position"] == 2278 and result["voltage_v"] == 12.2
    assert protocol.mock_calls == [call.ping(1), call.read_registers(1, 0, 71)]


@pytest.mark.parametrize("enable", [False, True])
def test_only_write_ram40_once_then_read_back(enable):
    protocol = Mock(spec=ST3215Protocol)
    data = _registers()
    data[40] = int(not enable)
    if not enable:
        data[42] += 1  # 卸力不要求旧目标匹配。
    target = bytes((int(enable),))
    protocol.read_registers.side_effect = [bytes(data), data[40:41], target, target]
    torque.set_torque(protocol, 1, enable=enable)
    assert protocol.mock_calls == [
        call.ping(1),
        call.read_registers(1, 0, 71),
        call.write_registers(1, 40, target),
        *[call.read_registers(1, 40, 1)] * 3,
    ]


@pytest.mark.parametrize("address", [3, 5, 8, 33, 42, 48, 58, 60, 64, 65, 66, 67])
def test_invalid_snapshot_cannot_enable(address):
    protocol = Mock(spec=ST3215Protocol)
    data = _registers()
    data[address] += 1
    protocol.read_registers.return_value = bytes(data)
    with pytest.raises(RuntimeError):
        torque.set_torque(protocol, 1, enable=True)
    protocol.write_registers.assert_not_called()


@pytest.mark.parametrize("lost_ack", [False, True])
def test_unconfirmed_enable_is_never_resent(lost_ack):
    protocol = Mock(spec=ST3215Protocol)
    protocol.read_registers.side_effect = [bytes(_registers()), b"\x01", b"\0", b"\x01"]
    if lost_ack:
        protocol.write_registers.side_effect = TimeoutError
    with pytest.raises(TimeoutError if lost_ack else RuntimeError):
        torque.set_torque(protocol, 1, enable=True)
    protocol.write_registers.assert_called_once_with(1, 40, b"\x01")
