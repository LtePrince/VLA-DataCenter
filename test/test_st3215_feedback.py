"""离线回放 2080 的 ST3215 寄存器读数，不打开串口。"""

import struct
from unittest.mock import Mock, call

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


@pytest.fixture
def managed_servo():
    device = ST3215Gripper(
        "sim", 1, lambda: None, follow=True, managed=True, boost_limit=400
    )
    device._must_release = True
    device._request = Mock()
    return device


def _loaded_state(*, speed, moving, load=85, goal=2270, torque=200):
    data = bytearray(_REGISTERS)
    data[40] = 1
    data[66] = moving
    struct.pack_into("<H", data, 42, goal)
    struct.pack_into("<H", data, 48, torque)
    struct.pack_into("<HH", data, 58, speed, load)
    return _read(data)


@pytest.mark.parametrize("speed", [0, 0x8001, 0x8064])
@pytest.mark.parametrize("moving", [0, 1])
def test_boost_accepts_loaded_closing_and_verifies_limit(managed_servo, speed, moving):
    state = _loaded_state(speed=speed, moving=moving)
    assert state.speed <= 0 and not state.load_reverse
    ready = Mock()
    managed_servo._request.side_effect = [b"", struct.pack("<H", 250)]
    managed_servo.set_torque_limit(state, 250, ready)
    assert managed_servo._request.call_args_list == [
        call(3, bytes((48, 250, 0)), 0, ready),
        call(2, bytes((48, 2)), 2, cleanup=False),
    ]


@pytest.mark.parametrize(
    ("speed", "moving", "load", "goal"),
    [
        (1, 0, 85, 2270),
        (1, 1, 85, 2270),
        (0x8001, 1, 0, 2270),
        (0x8001, 1, 0x400 | 85, 2270),
        (0x8001, 1, 201, 2270),
        (0x8001, 1, 85, 2278),
        (0x8001, 1, 85, 2279),
    ],
)
def test_boost_still_requires_closing_load(managed_servo, speed, moving, load, goal):
    state = _loaded_state(speed=speed, moving=moving, load=load, goal=goal)
    with pytest.raises(RuntimeError, match="禁止加力"):
        managed_servo.set_torque_limit(state, 250, Mock())
    managed_servo._request.assert_not_called()


def test_opening_can_restore_base_limit(managed_servo):
    state = _loaded_state(speed=1, moving=1, load=0, goal=2300, torque=250)
    managed_servo._request.side_effect = [b"", struct.pack("<H", 200)]
    managed_servo.set_torque_limit(state, 200, Mock())
    assert managed_servo._request.call_args_list[0].args[1] == bytes((48, 200, 0))
