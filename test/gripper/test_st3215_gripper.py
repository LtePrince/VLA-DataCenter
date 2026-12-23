"""使用模拟舵机检查 ST3215 夹爪配置、连接管理与状态快照。"""

from dataclasses import replace
from unittest.mock import call, patch

import pytest

from vla_datacenter.configs.st3215gripper import ST3215GripperConfig
from vla_datacenter.drivers.gripper.base import ServoState
from vla_datacenter.drivers.gripper.st3215gripper import ST3215Gripper
from vla_datacenter.types.st3215 import ServoMode


@pytest.fixture
def config():
    return ST3215GripperConfig(
        closed_count=1921, open_count=2722, speed=100, acceleration=5, torque_limit=200
    )


@pytest.fixture
def servo_class():
    with patch(
        "vla_datacenter.drivers.gripper.st3215gripper.ST3215Servo", autospec=True
    ) as cls:
        yield cls


@pytest.fixture
def gripper(servo_class, config):
    return ST3215Gripper("sim", 7, config)


@pytest.fixture
def sample():
    return ServoState(
        position=2188,
        goal=2250,
        enabled=True,
        torque=200,
        offset=0,
        low=0,
        high=4095,
        load=56,
        voltage=12.2,
        temperature=34,
        moving=True,
        speed=30,
        current=45,
        servo_id=7,
    )


def test_initialize_syncs_parameters_on_request(gripper, sample):
    servo = gripper._servo
    before = replace(sample, torque=1000, acceleration=1, goal_speed=300)
    limited = replace(before, torque=200)
    accelerated = replace(limited, acceleration=5)
    ready = replace(accelerated, goal_speed=100)
    servo.read.side_effect = [before, limited, accelerated, ready]

    gripper.open()
    assert servo.mock_calls == [call.open()]
    gripper.initialize()
    assert servo.mock_calls == [
        call.open(),
        call.read(),
        call.set_torque_limit(200),
        call.read(),
        call.set_acceleration(5),
        call.read(),
        call.set_speed(100),
        call.read(),
    ]
    assert replace(gripper.state, opening=None) == ready
    assert gripper.state.speed == 30


def test_initialize_only_writes_changed_settings(gripper, config, sample):
    servo = gripper._servo
    aligned = replace(sample, acceleration=5, goal_speed=100, speed=0)
    servo.read.return_value = aligned
    gripper.open()
    gripper.initialize()
    assert servo.mock_calls == [call.open(), call.read()]

    config.speed = 400
    servo.reset_mock()
    servo.read.side_effect = [aligned, replace(aligned, goal_speed=400)]
    gripper.initialize()
    assert servo.mock_calls == [call.read(), call.set_speed(400), call.read()]
    assert gripper.state.goal_speed == 400


def test_initialize_stops_on_write_timeout(gripper, sample):
    servo = gripper._servo
    servo.read.return_value = replace(sample, torque=300)
    servo.set_torque_limit.side_effect = TimeoutError
    gripper.open()
    with pytest.raises(TimeoutError):
        gripper.initialize()
    assert gripper.state is None
    assert servo.mock_calls == [call.open(), call.read(), call.set_torque_limit(200)]


def test_initialize_does_not_write_velocity_mode(gripper, sample):
    servo = gripper._servo
    servo.read.return_value = replace(sample, mode=ServoMode.VELOCITY)
    gripper.open()
    with pytest.raises(RuntimeError, match="位置模式"):
        gripper.initialize()
    assert servo.mock_calls == [call.open(), call.read()]


def test_gripper_keeps_config_and_delegates_connection(servo_class, config, gripper):
    servo_class.assert_called_once_with("sim", 7)
    servo = servo_class.return_value
    assert not servo.mock_calls
    assert gripper._config is config
    assert gripper.state is None

    gripper.open()
    assert servo.mock_calls == [call.open()]
    gripper.ping()
    assert servo.mock_calls == [call.open(), call.ping()]
    gripper.close()
    assert gripper.state is None
    assert servo.mock_calls == [call.open(), call.ping(), call.close()]


def test_gripper_propagates_ping_timeout(servo_class, gripper):
    servo = servo_class.return_value
    servo.ping.side_effect = TimeoutError("舵机未应答")
    gripper.open()
    with pytest.raises(TimeoutError, match="舵机未应答"):
        gripper.ping()
    assert servo.mock_calls == [call.open(), call.ping()]


@pytest.mark.parametrize(
    ("name", "field", "value"),
    [
        ("speed", "goal_speed", 450),
        ("acceleration", "acceleration", 9),
        ("torque_limit", "torque", 150),
    ],
)
def test_set_parameter_updates_config_after_confirmation(
    gripper, config, sample, name, field, value
):
    servo = gripper._servo
    setter = getattr(gripper, f"set_{name}")
    write = getattr(call, f"set_{name}")(value)
    original = getattr(config, name)
    servo.read.side_effect = [sample, replace(sample, **{field: value}), TimeoutError]

    with pytest.raises(RuntimeError, match="回读"):
        setter(value)
    assert getattr(config, name) == original
    assert getattr(gripper.state, field) == getattr(sample, field)

    setter(value)
    assert getattr(config, name) == getattr(gripper.state, field) == value
    with pytest.raises(TimeoutError):
        setter(original)
    assert getattr(config, name) == value
    assert gripper.state is None
    assert servo.mock_calls == [
        write,
        call.read(),
        write,
        call.read(),
        getattr(call, f"set_{name}")(original),
        call.read(),
    ]


@pytest.mark.parametrize(
    ("position", "opening"),
    [(1780, 0.0), (1921, 0.0), (2188, 1 / 3), (2722, 1.0), (2800, 1.0)],
)
def test_read_normalizes_only_opening(gripper, sample, position, opening):
    raw = replace(sample, position=position)
    gripper._servo.read.return_value = raw
    state = gripper.read()
    assert state.opening == pytest.approx(opening)
    assert replace(state, opening=None) == raw
    assert gripper.state is state
    assert gripper._servo.mock_calls == [call.read()]


def test_state_is_read_only_and_cleared_on_failure_or_close(gripper, sample):
    servo = gripper._servo
    servo.read.side_effect = [sample, TimeoutError, replace(sample, position=2722)]
    assert gripper.state is None
    first = gripper.read()
    assert gripper.state is first
    assert gripper.state.position == sample.position
    servo.read.assert_called_once_with()
    with pytest.raises(AttributeError):
        gripper.state = None
    with pytest.raises(TimeoutError):
        gripper.read()
    assert gripper.state is None
    assert gripper.read().opening == 1.0
    gripper.close()
    assert gripper.state is None
    assert servo.mock_calls == [call.read(), call.read(), call.read(), call.close()]


def test_opening_unavailable_without_span_or_in_step_mode(gripper, config, sample):
    step = replace(sample, mode=ServoMode.STEP)
    gripper._servo.read.side_effect = [step, sample]
    assert gripper.read() == step
    config.open_count = config.closed_count
    assert gripper.read() == sample


@pytest.fixture(params=["enable", "disable"])
def switch(request, gripper, sample):
    """预先读取静止状态，便于检查切换后是否仍沿用旧快照。"""
    before = replace(
        sample,
        enabled=request.param == "disable",
        goal=sample.position,
        feedback_goal=sample.position,
        moving=False,
        speed=0,
        load=0,
        current=0,
    )
    gripper._servo.read.return_value = before
    gripper.read()
    gripper._servo.reset_mock()
    return request.param, before


@pytest.mark.parametrize("delayed", [False, True])
def test_switch_reads_back_without_resending(gripper, switch, delayed):
    command, before = switch
    servo = gripper._servo
    after = replace(before, enabled=not before.enabled)
    replies = [before, after] if delayed else [after]
    servo.read.side_effect = replies
    getattr(gripper, command)()
    assert gripper.state.enabled is after.enabled
    assert gripper.state.opening == pytest.approx(1 / 3)
    assert servo.mock_calls == [getattr(call, command)()] + [call.read()] * len(replies)


def test_switch_keeps_last_readback_on_mismatch(gripper, switch):
    command, before = switch
    gripper._servo.read.side_effect = [before, replace(before, temperature=35)]
    with pytest.raises(RuntimeError):
        getattr(gripper, command)()
    assert gripper.state.enabled is before.enabled
    assert gripper.state.temperature == 35
    assert gripper._servo.mock_calls == [
        getattr(call, command)(),
        call.read(),
        call.read(),
    ]


@pytest.mark.parametrize("read_count", [0, 1, 2])
def test_switch_clears_state_on_io_failure(gripper, switch, read_count):
    command, before = switch
    servo = gripper._servo
    error = TimeoutError("舵机未应答")
    if read_count == 0:
        getattr(servo, command).side_effect = error
    else:
        servo.read.side_effect = [before] * (read_count - 1) + [error]
    with pytest.raises(TimeoutError) as exc:
        getattr(gripper, command)()
    assert exc.value is error
    assert gripper.state is None
    assert servo.mock_calls == [getattr(call, command)()] + [call.read()] * read_count


@pytest.mark.parametrize(("opening", "goal"), [(0.0, 1921), (0.5, 2322), (1.0, 2722)])
def test_move_reads_mode_and_refreshes_feedback_without_waiting(
    gripper, sample, opening, goal
):
    servo = gripper._servo
    after = replace(sample, goal=goal, goal_speed=100, acceleration=5)
    servo.read.side_effect = [sample, after]
    assert gripper.move(opening) is None
    assert servo.mock_calls == [
        call.read(),
        call.move(goal, 100, 5, mode=sample.mode),
        call.read(),
    ]
    assert replace(gripper.state, opening=None) == after
    assert gripper.state.opening == pytest.approx(1 / 3)


def test_move_reuses_snapshot_with_reversed_calibration(gripper, config, sample):
    config.closed_count, config.open_count = 2722, 1921
    config.speed, config.acceleration = 450, 9
    servo = gripper._servo
    servo.read.side_effect = [
        sample,
        replace(sample, goal=2522, goal_speed=450, acceleration=9),
    ]
    gripper.read()
    gripper.move(0.25)
    assert servo.mock_calls == [
        call.read(),
        call.move(2522, 450, 9, mode=sample.mode),
        call.read(),
    ]
    assert gripper.state.opening == pytest.approx(2 / 3)


def test_move_closed_keeps_target_when_contact_stops_motion(config):
    """模拟薄物体让夹爪停在全闭点前 4 格，检查实际下发的寄存器。"""
    with patch("vla_datacenter.drivers.gripper.st3215servo.ST3215Protocol") as protocol:
        gripper = ST3215Gripper("sim", 7, config)
        registers = bytearray(71)
        registers[40] = 1
        registers[48:50] = (200).to_bytes(2, "little")
        registers[56:58] = (1925).to_bytes(2, "little")
        before = bytes(registers[3:])
        registers[42:44] = (1921).to_bytes(2, "little")
        registers[60] = 80
        bus = protocol.return_value
        bus.read_registers.side_effect = [before, bytes(registers[3:])]

        gripper.move(0.0)

    assert bus.mock_calls == [
        call.read_registers(7, 3, 68),
        call.write_registers(7, 41, bytes.fromhex("05 81 07 00 00 64 00")),
        call.read_registers(7, 3, 68),
    ]
    assert gripper.state.enabled and not gripper.state.moving
    assert gripper.state.goal == 1921
    assert gripper.state.opening == pytest.approx(4 / 801)
    assert gripper.state.load == 80


@pytest.mark.parametrize("opening", [-0.01, 1.01, float("nan")])
def test_move_rejects_invalid_opening_without_io(gripper, opening):
    with pytest.raises(ValueError):
        gripper.move(opening)
    assert not gripper._servo.mock_calls


def test_move_rejects_zero_span_without_io(gripper, config):
    config.open_count = config.closed_count
    with pytest.raises(ValueError):
        gripper.move(0.5)
    assert not gripper._servo.mock_calls


@pytest.mark.parametrize("failure", ["move", "read"])
def test_move_timeout_clears_state_without_resending(gripper, sample, failure):
    servo = gripper._servo
    servo.read.return_value = sample
    gripper.read()
    getattr(servo, failure).side_effect = TimeoutError
    with pytest.raises(TimeoutError):
        gripper.move(1.0)
    assert gripper.state is None
    expected = [call.read(), call.move(2722, 100, 5, mode=sample.mode)]
    if failure == "read":
        expected.append(call.read())
    assert servo.mock_calls == expected
