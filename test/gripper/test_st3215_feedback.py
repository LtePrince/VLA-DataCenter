"""离线回放 2080 的 ST3215 寄存器读数，不打开串口。"""

import struct
from unittest.mock import Mock

import pytest

from vla_datacenter.drivers.gripper import ServoState
from vla_datacenter.drivers.gripper.st3215servo import ST3215Servo
from vla_datacenter.utils.protocol import ST3215Protocol

_REGISTERS = bytes.fromhex(
    "03 0a 00 09 0b 01 00 00 01 00 00 ff 0f 50 a0 3c "
    "e8 03 0c 2d 2d 20 20 00 00 00 00 00 36 01 01 00 "
    "00 00 14 c8 50 0a fa c8 00 64 e7 08 00 00 b8 0b "
    "c8 00 00 00 00 00 00 01 e6 08 00 00 00 00 7a 23 "
    "00 00 00 e6 08 00 00"
)


def _read(registers: bytes | bytearray) -> ServoState:
    device = ST3215Servo("sim", 1)
    device._protocol = Mock(spec=ST3215Protocol)
    device._protocol.read_registers.return_value = bytes(registers[3:71])
    state = device.read()
    device._protocol.read_registers.assert_called_once_with(1, 3, 68)
    return state


def test_read_st3215_snapshot():
    assert _read(_REGISTERS) == ServoState(
        model=2825,
        servo_id=1,
        acceleration=100,
        goal_speed=3000,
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


@pytest.mark.parametrize("pending", [0, 1, 128])
@pytest.mark.parametrize("fault", [0, 0x24])
def test_pending_command_and_fault_bits_are_reported(pending, fault):
    data = bytearray(_REGISTERS)
    data[64:66] = bytes((pending, fault))
    state = _read(data)
    assert state.pending is bool(pending)
    assert state.fault == fault


@pytest.mark.parametrize(
    ("speed", "moving", "load"),
    [(0, 0, 0), (0x8064, 1, 85), (0x8001, 1, 0x400 | 85), (0, 0, 200)],
)
def test_loaded_grip_snapshot(speed, moving, load):
    data = bytearray(_REGISTERS)
    data[40] = 1
    data[66] = moving
    struct.pack_into("<BHHH", data, 41, 10, 1700, 0, 200)
    struct.pack_into("<HH", data, 58, speed, load)
    state = _read(data)
    assert state.enabled and state.moving is bool(moving)
    assert state.speed == -(speed & 0x7FFF)
    assert state.load == load & 0x3FF
    assert state.load_reverse is bool(load & 0x400)
    assert (state.goal, state.goal_speed, state.acceleration) == (1700, 200, 10)
    assert state.position == 2278 and state.torque == 200
