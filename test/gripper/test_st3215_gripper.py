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
