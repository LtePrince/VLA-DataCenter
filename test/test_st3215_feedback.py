"""离线回放 2080 的 ST3215 寄存器读数，不打开串口。"""

import struct
from unittest.mock import Mock

import pytest

from vla_datacenter.drivers.gripper import ServoState, ST3215Gripper

_REGISTERS = bytes.fromhex(
    "03 0a 00 09 0b 01 00 00 01 00 00 ff 0f 50 a0 3c "
    "e8 03 0c 2d 2d 20 20 00 00 00 00 00 36 01 01 00 "
    "00 00 14 c8 50 0a fa c8 00 64 e7 08 00 00 b8 0b "
    "c8 00 00 00 00 00 00 01 e6 08 00 00 00 00 7a 23 "
    "00 00 00 e6 08 00 00"
)


def _read(registers: bytes | bytearray) -> ServoState:
    device = ST3215Gripper("sim", 1, lambda: None, follow=False)
    device._request = Mock(return_value=bytes(registers[3:71]))
    state = device.read()
    device._request.assert_called_once_with(2, bytes((3, 68)), 68)
    return state


def test_read_st3215_snapshot():
    assert _read(_REGISTERS) == ServoState(
        position=2278,
        goal=2279,
        enabled=False,
        torque=200,
        max_torque=1000,
        offset=0,
        low=0,
        high=4095,
        load=0,
        voltage=12.2,
        temperature=35,
        moving=False,
        speed=0,
        current=0,
        feedback_goal=2278,
    )


@pytest.mark.parametrize(
    ("speed", "current", "expected"),
    [
        (0x8123, 0x0456, (-291, 1110)),
        (0x0210, 0x8321, (528, -801)),
        (0x8000, 0, (0, 0)),
    ],
)
def test_direction_and_feedback_goal(speed, current, expected):
    data = bytearray(_REGISTERS)
    struct.pack_into("<H", data, 58, speed)
    struct.pack_into("<HH", data, 67, 2301, current)
    state = _read(data)
    assert (state.speed, state.current) == expected
    assert (state.position, state.goal, state.feedback_goal) == (2278, 2279, 2301)


@pytest.mark.parametrize(
    ("address", "value", "message"),
    [(64, 1, "待执行指令"), (64, 128, "待执行指令"), (65, 0x24, "舵机故障 0x24")],
)
def test_reject_pending_command_or_fault(address, value, message):
    data = bytearray(_REGISTERS)
    data[address] = value
    with pytest.raises(RuntimeError, match=message):
        _read(data)
