"""用机械限位和延迟反馈模拟空爪自动标定。"""

from dataclasses import replace
from itertools import count
from unittest.mock import patch

import pytest

from vla_datacenter.configs.st3215gripper import ST3215GripperConfig
from vla_datacenter.drivers.gripper import st3215gripper as driver
from vla_datacenter.drivers.gripper.base import ServoState


class SimServo:
    lower, upper = 1921, 2722
    stall_open = False

    def __init__(self):
        self.state = ServoState(
            position=2200,
            goal=2200,
            feedback_goal=2200,
            moving=False,
            load=0,
            enabled=True,
            torque=250,
            goal_speed=350,
            acceleration=12,
            low=0,
            high=4095,
            offset=0,
            voltage=12,
            temperature=30,
        )
        self.pending = []

    def read(self):
        return self.pending.pop(0) if self.pending else self.state

    def move(self, position, speed, acceleration, *, mode):
        old = self.state
        assert 0 < abs(position - old.position) <= 16
        assert 0 < old.torque <= 100
        assert 0 < speed <= 100 and 0 < acceleration <= 5
        command = replace(
            old,
            goal=position,
            feedback_goal=position,
            enabled=True,
            goal_speed=speed,
            acceleration=acceleration,
        )
        self.pending = [old]  # 首帧仍是上一条指令的反馈
        if old.position == 2200:
            # 起步时位置短暂不变，负载波动。
            peak = replace(command, load=old.torque)
            self.pending.extend([peak, peak, command, peak])
        if self.stall_open and position > old.position:
            self.state = replace(command, load=0)
            return
        actual = max(self.lower, min(position, self.upper))
        self.state = replace(
            command,
            position=actual,
            load=old.torque if actual != position else 0,
            load_reverse=position > actual,
        )

    def disable(self):
        self.pending.clear()
        self.state = replace(self.state, enabled=False, load=0)

    def set_torque_limit(self, limit):
        self.state = replace(self.state, torque=limit)

    def set_speed(self, speed):
        self.state = replace(self.state, goal_speed=speed)

    def set_acceleration(self, acceleration):
        self.state = replace(self.state, acceleration=acceleration)


@pytest.fixture
def rig():
    servo = SimServo()
    config = ST3215GripperConfig(1900, 2750, 200, 8, 180, target_opening=110 / 178)
    with (
        patch.object(driver, "ST3215Servo", return_value=servo),
        patch.object(driver, "time") as clock,
    ):
        clock.monotonic.side_effect = count(0, 0.01).__next__
        yield driver.ST3215Gripper("sim", 1, config), config, servo


def assert_restored(servo):
    state = servo.state
    assert not state.enabled
    assert (state.goal_speed, state.acceleration, state.torque) == (350, 12, 250)


@pytest.mark.parametrize("reverse", [False, True])
def test_calibrate_finds_both_stops(rig, reverse):
    gripper, config, servo = rig
    closed, opened = servo.lower, servo.upper
    if reverse:
        config.closed_count, config.open_count = config.open_count, config.closed_count
        closed, opened = servo.upper, servo.lower
    expected = replace(config, closed_count=closed, open_count=opened)
    # 重复标定保存原始机械端点，工作目标只按本次实测行程换算一次。
    for _ in range(2):
        assert gripper.calibrate() == (closed, opened)
        assert config == expected
        assert config.target_open_count == (2227 if reverse else 2416)
        assert gripper.state.opening == 1.0
        assert_restored(servo)


@pytest.mark.parametrize(
    "flags",
    [
        dict(moving=True),
        dict(speed=1),
        dict(load=49),
        dict(load=0, speed=12, moving=True),
    ],
)
def test_calibrate_needs_twenty_identical_positions_at_each_stop(rig, flags):
    gripper, _, servo = rig
    read = servo.read
    closing = opening = 0

    def feedback():
        nonlocal closing, opening
        state = read()
        if state.enabled and state.position == servo.lower and state.goal < servo.lower:
            closing += 1
            # 前 19 帧均带载静止。再走 1 格后必须重新累计 20 帧。
            if closing <= 19:
                return replace(state, position=servo.lower + 1)
            return replace(state, **flags)
        if state.enabled and state.position == servo.upper and state.goal > servo.upper:
            opening += 1
            if opening <= 19:
                return replace(state, position=servo.upper - 1)
            return replace(state, **flags)
        return state

    with patch.object(servo, "read", side_effect=feedback):
        assert gripper.calibrate() == (servo.lower, servo.upper)
    assert closing == opening == 19 + 20
    assert_restored(servo)


def test_calibration_updates_grip_goal_and_reports_each_phase(rig):
    gripper, config, servo = rig
    assert gripper.calibrate() == (1921, 2722)
    assert config.target_open_count == 2416
    servo.lower, servo.upper = 2000, 2800
    phases = []

    def report(phase):
        phases.append((phase, servo.state.position))

    assert config.grip_count == 1821
    assert gripper.calibrate(on_phase=report) == (2000, 2800)
    assert phases == [("closing", 2722), ("opening", 2000)]
    assert config.grip_count == 1900
    assert config.target_open_count == 2494
    with patch.object(servo, "move") as command:
        gripper.grip()
    command.assert_called_once_with(1900, 200, 8, mode=servo.state.mode)


@pytest.mark.parametrize("phase", ["closing", "opening"])
def test_calibration_cancel_stops_mid_motion_and_restores(rig, phase):
    gripper, config, servo = rig
    before = replace(config)
    phases = []

    def cancelled():
        return phases[-1] == phase and servo.state.enabled

    with pytest.raises(InterruptedError, match="标定已停止"):
        gripper.calibrate(on_phase=phases.append, cancelled=cancelled)
    assert phases == (["closing"] if phase == "closing" else ["closing", "opening"])
    assert servo.state.position == (
        2200 - 16 if phase == "closing" else servo.lower + 16
    )
    assert config == before
    assert_restored(servo)


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("travel", [700, 1400])
def test_calibration_accepts_mechanical_span_at_both_limits(rig, travel, reverse):
    gripper, config, servo = rig
    servo.upper = servo.lower + travel
    if reverse:
        config.closed_count, config.open_count = config.open_count, config.closed_count
    # 从张开止挡出发，闭合和张开两个方向都要走完实测行程。
    servo.state = replace(servo.state, position=servo.lower if reverse else servo.upper)
    closed, opened = gripper.calibrate()
    assert (closed, opened) == (
        (servo.upper, servo.lower) if reverse else (servo.lower, servo.upper)
    )
    assert abs(config.open_count - config.closed_count) == travel
    assert_restored(servo)


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("travel", [699, 1401])
def test_calibration_rejects_invalid_mechanical_span(rig, travel, reverse):
    gripper, config, servo = rig
    if reverse:
        config.closed_count, config.open_count = config.open_count, config.closed_count
    before = replace(config)
    servo.upper = servo.lower + travel
    with pytest.raises(RuntimeError, match="标定行程"):
        gripper.calibrate()
    assert config == before
    assert_restored(servo)


def test_calibrate_rejects_zero_travel_when_opening_is_stuck(rig):
    gripper, config, servo = rig
    before = replace(config)
    servo.stall_open = True
    with pytest.raises(RuntimeError, match="标定行程"):
        gripper.calibrate()
    assert servo.state.position == servo.lower
    assert servo.state.goal > servo.state.position
    assert config == before
    assert_restored(servo)


def test_calibrate_times_out_on_continuous_one_count_jitter(rig):
    gripper, config, servo = rig
    before = replace(config)
    read = servo.read
    jitter = count()

    def feedback():
        state = read()
        if state.enabled and state.position == servo.upper:
            return replace(state, position=servo.upper - next(jitter) % 2)
        return state

    with patch.object(servo, "read", side_effect=feedback), pytest.raises(TimeoutError):
        gripper.calibrate()
    assert config == before
    assert_restored(servo)


def test_calibrate_starting_at_closed_stop(rig):
    gripper, config, servo = rig
    servo.state = replace(servo.state, position=servo.lower, enabled=False)
    config.torque_limit = 80
    assert gripper.calibrate() == (servo.lower, servo.upper)
    assert config.torque_limit == 80
    assert_restored(servo)


def test_calibrate_rejects_unloaded_software_limit(rig):
    gripper, config, servo = rig
    before = replace(config)
    servo.state = replace(servo.state, low=2000)
    with pytest.raises(RuntimeError, match="搜索边界"):
        gripper.calibrate()
    assert servo.state.position == 2000
    assert config == before
    assert_restored(servo)


def test_calibrate_disables_on_lost_motion_reply(rig):
    gripper, config, servo = rig
    before = replace(config)
    move = servo.move

    def lost_reply(*args, **kwargs):
        move(*args, **kwargs)
        raise TimeoutError("运动应答超时")

    with patch.object(servo, "move", side_effect=lost_reply) as command:
        with pytest.raises(TimeoutError, match="运动应答超时"):
            gripper.calibrate()
    command.assert_called_once()
    assert config == before
    assert_restored(servo)


def test_calibrate_only_commits_after_restoration(rig):
    gripper, config, servo = rig
    before = replace(config)
    with patch.object(servo, "set_speed"):
        with pytest.raises(RuntimeError, match="恢复运动参数"):
            gripper.calibrate()
    assert not servo.state.enabled
    assert config == before
