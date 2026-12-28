"""用可控时钟验证 ST3215 夹紧计时和速度寄存器写入。"""

from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock, call

import pytest

from vla_datacenter.configs.st3215gripper import ST3215GripperConfig
from vla_datacenter.drivers.gripper import st3215gripper as driver
from vla_datacenter.drivers.gripper.base import ServoState


@pytest.fixture
def rig(monkeypatch):
    cfg = ST3215GripperConfig(287, 1339, 400, 20, 200, 110 / 178)
    servo = Mock()
    clock = SimpleNamespace(now=0.0, close_s=1.1)
    state = ServoState(
        position=500,
        goal=500,
        enabled=False,
        load=0,
        torque=200,
        goal_speed=400,
        acceleration=20,
        voltage=12,
        temperature=30,
        offset=0,
        low=0,
        high=4095,
        moving=False,
    )

    def update(**values):
        nonlocal state
        state = replace(state, **values)

    def move(goal, speed, acceleration, *, mode):
        update(goal=goal, enabled=True, goal_speed=speed, acceleration=acceleration)
        if goal == cfg.target_open_count:
            clock.now += 2  # 张开耗时不能计入闭合时间。
            update(position=goal)
        else:
            assert goal == cfg.grip_count
            clock.now += clock.close_s
            update(position=cfg.closed_count, load=200)

    def disable():
        clock.now += 1  # 失能确认耗时同样不计入。
        update(enabled=False, load=0)

    def sleep(delay):
        clock.now += delay

    servo.move.side_effect = move
    servo.disable.side_effect = disable
    servo.read.side_effect = lambda: state
    servo.set_speed.side_effect = lambda speed: update(goal_speed=speed)
    monkeypatch.setattr(driver, "ST3215Servo", lambda *args: servo)
    monkeypatch.setattr(
        driver, "time", SimpleNamespace(monotonic=lambda: clock.now, sleep=sleep)
    )
    return driver.ST3215Gripper("sim", 1, cfg), cfg, servo, clock, update


@pytest.mark.parametrize("elapsed,new_speed", [(1.5, 600), (1.0, 400), (0.6, 240)])
def test_one_cycle_scales_only_speed_and_does_not_retest(rig, elapsed, new_speed):
    gripper, cfg, servo, clock, _ = rig
    clock.close_s = elapsed
    phases = []
    result = gripper.calibrate_speed(110, target_close_s=1.0, on_phase=phases.append)
    assert phases == ["opening", "closing"]
    assert result.elapsed_s == pytest.approx(elapsed)
    assert result.measured_mm_s == pytest.approx(110 / elapsed)
    assert result.old_speed == 400
    assert result.new_speed == cfg.speed == new_speed
    assert cfg.acceleration == 20
    assert not gripper.state.enabled
    assert servo.move.call_args_list == [
        call(937, 400, 20, mode=0),
        call(187, 400, 20, mode=0),
    ]
    servo.disable.assert_called_once()
    servo.set_speed.assert_called_once_with(new_speed)
    servo.set_acceleration.assert_not_called()


@pytest.mark.parametrize("target_close_s,expected", [(1.0, 356), (2.0, 178)])
def test_speed_scales_by_time_after_recalibration(rig, target_close_s, expected):
    gripper, cfg, servo, clock, _ = rig
    cfg.target_opening = 0.5
    cfg.closed_count, cfg.open_count = 400, 1200
    clock.close_s = 0.89
    result = gripper.calibrate_speed(89, target_close_s=target_close_s)
    assert result.measured_mm_s == pytest.approx(100)
    assert result.new_speed == expected
    assert servo.move.call_args_list == [
        call(800, 400, 20, mode=0),
        call(300, 400, 20, mode=0),
    ]


@pytest.mark.parametrize("phase", ["opening", "closing"])
def test_cancel_stops_without_applying_speed(rig, phase):
    gripper, cfg, servo, _, _ = rig
    cancelled = False

    def stop(name):
        nonlocal cancelled
        cancelled = name == phase

    with pytest.raises(InterruptedError):
        gripper.calibrate_speed(
            110, target_close_s=1.0, on_phase=stop, cancelled=lambda: cancelled
        )
    assert servo.move.call_count == (0 if phase == "opening" else 1)
    assert not gripper.state.enabled and cfg.speed == 400
    servo.set_speed.assert_not_called()


@pytest.mark.parametrize(
    "failure", ["opening", "missing_load", "late", "fault", "lost_reply", "wrong_speed"]
)
def test_failure_releases_and_preserves_speed(rig, failure):
    gripper, cfg, servo, clock, update = rig
    move = servo.move.side_effect

    def interrupt(goal, *args, **kwargs):
        move(goal, *args, **kwargs)
        if failure == "opening":
            update(load=151)
        elif goal == cfg.grip_count:
            if failure == "missing_load":
                update(load=199)
                clock.now += gripper._SPEED_TIMEOUT - clock.close_s - 0.01
            if failure == "late":
                clock.now += gripper._SPEED_TIMEOUT
            if failure == "fault":
                update(fault=2)
            if failure == "lost_reply":
                raise TimeoutError("夹持应答超时")
            if failure == "wrong_speed":
                update(goal_speed=12)

    servo.move.side_effect = interrupt
    with pytest.raises((TimeoutError, RuntimeError)):
        gripper.calibrate_speed(110, target_close_s=1.0)
    servo.disable.assert_called_once()
    assert not gripper.state.enabled and cfg.speed == 400
    servo.set_speed.assert_not_called()


def test_unconfirmed_speed_is_not_adopted(rig):
    gripper, cfg, servo, _, _ = rig
    servo.set_speed.side_effect = None
    with pytest.raises(RuntimeError, match="回读"):
        gripper.calibrate_speed(110, target_close_s=1.0)
    assert cfg.speed == 400 and not gripper.state.enabled
