"""用模拟协议检查 ST3215 寄存器读写和运动指令，不打开串口。"""

from unittest.mock import Mock, call

import pytest

from vla_datacenter.drivers.gripper.st3215servo import ST3215Servo
from vla_datacenter.types.st3215 import Register, ServoMode, TorqueSwitch
from vla_datacenter.utils.protocol import ST3215Protocol


@pytest.fixture
def servo():
    device = ST3215Servo("sim", 7)
    device._protocol = Mock(spec=ST3215Protocol)
    return device


@pytest.mark.parametrize(
    ("mode", "payload"),
    [
        (ServoMode.POSITION, b"\x00"),
        (ServoMode.VELOCITY, b"\x01"),
        (ServoMode.PWM, b"\x02"),
        (ServoMode.STEP, b"\x03"),
    ],
)
def test_set_mode_writes_one_byte_once(servo, mode, payload):
    servo.set_mode(mode)
    assert servo._protocol.mock_calls == [call.write_registers(7, 33, payload)]


@pytest.mark.parametrize(
    ("command", "payload"),
    [(ST3215Servo.unlock_eeprom, b"\x00"), (ST3215Servo.lock_eeprom, b"\x01")],
)
def test_eeprom_lock_writes_one_byte_once(servo, command, payload):
    command(servo)
    servo._protocol.write_registers.assert_called_once_with(7, 55, payload)


def test_move_position_writes_once_without_reading(servo):
    servo.move(2200, 100, 5, mode=ServoMode.POSITION)
    assert servo._protocol.mock_calls == [
        call.write_registers(7, 41, bytes.fromhex("05 98 08 00 00 64 00")),
    ]


@pytest.mark.parametrize("mode", [ServoMode.VELOCITY, ServoMode.PWM, ServoMode.STEP])
def test_move_rejects_unsupported_modes_without_io(servo, mode):
    with pytest.raises(NotImplementedError):
        servo.move(2200, 100, 5, mode=mode)
    assert not servo._protocol.mock_calls


def test_move_accepts_mode_from_read_snapshot(servo):
    data = bytearray(68)
    data[Register.MODE - 3] = ServoMode.PWM
    servo._protocol.read_registers.return_value = bytes(data)
    state = servo.read()
    assert state.mode == ServoMode.PWM
    with pytest.raises(NotImplementedError):
        servo.move(2200, 100, 5, mode=state.mode)
    assert servo._protocol.mock_calls == [call.read_registers(7, 3, 68)]


def test_move_uses_explicit_mode_after_set_mode(servo):
    servo.set_mode(ServoMode.POSITION)
    with pytest.raises(NotImplementedError):
        servo.move(2200, 100, 5, mode=ServoMode.STEP)
    assert servo._protocol.mock_calls == [call.write_registers(7, 33, b"\x00")]


@pytest.mark.parametrize(
    ("command", "payload"),
    [(ST3215Servo.enable, b"\x01"), (ST3215Servo.disable, b"\x00")],
)
def test_torque_switch_writes_one_byte_once(servo, command, payload):
    command(servo)
    servo._protocol.write_registers.assert_called_once_with(7, 40, payload)


@pytest.mark.parametrize(
    ("switch", "enabled"), [(TorqueSwitch.DISABLE, False), (TorqueSwitch.ENABLE, True)]
)
def test_read_torque_switch(servo, switch, enabled):
    data = bytearray(68)
    data[Register.TORQUE_ENABLE - 3] = switch
    servo._protocol.read_registers.return_value = bytes(data)
    assert servo.read().enabled is enabled


def test_damping_is_not_a_boolean_torque_state(servo):
    data = bytearray(68)
    data[Register.TORQUE_ENABLE - 3] = 2
    servo._protocol.read_registers.return_value = bytes(data)
    with pytest.raises(RuntimeError, match="不支持扭矩开关值 2"):
        servo.read()
