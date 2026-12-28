import math
from unittest.mock import Mock

import pytest

from vla_datacenter.cli.main import main
from vla_datacenter.drivers.arm import ArmNotReady
from vla_datacenter.runtime.arm import hold_current
from vla_datacenter.utils import control_lock as control
from vla_datacenter.utils.control_lock import ArmBusy, control_lock

CHANNEL = "can_test"


def test_fixed_seven_axis_mit_target_despite_mutable_feedback(robot, monkeypatch):
    robot.status.mode_feedback = 6
    check = Mock()
    monkeypatch.setattr(control, "check_old_controllers", check)
    initial = tuple(robot.angles)
    send = robot.move_mit

    def drifting_feedback(**command):
        send(**command)
        robot.angles[command["joint_index"] - 1] += 0.001

    monkeypatch.setattr(robot, "move_mit", drifting_feedback)
    assert hold_current(CHANNEL, "v111", 0.2) == initial
    check.assert_called_once()
    cycle = [
        dict(joint_index=j, p_des=q, v_des=0.0, kp=10.0, kd=0.8, t_ff=0.0)
        for j, q in enumerate(initial, 1)
    ]
    assert len(robot.sent) >= 7 * 10
    assert robot.sent == cycle * (len(robot.sent) // 7)
    assert not robot.connected


def test_hold_loses_lease_before_next_joint(robot, tmp_path, monkeypatch):
    robot.status.mode_feedback = 6
    send = robot.move_mit

    def remove_lock(**command):
        send(**command)
        (tmp_path / f"{CHANNEL}.lock").unlink()

    monkeypatch.setattr(robot, "move_mit", remove_lock)
    with pytest.raises(ArmBusy, match="控制锁"):
        hold_current(CHANNEL, "v111", 0.2)
    assert len(robot.sent) == 1 and not robot.connected


@pytest.mark.parametrize(
    "fault",
    [
        "disabled",
        "fault",
        "limit",
        "nan",
        "short",
        "stale_group",
        "estop",
        "teaching",
        "wrong_firmware",
        "not_can",
        "unknown_motion",
        "unfinished_trajectory",
        "moving",
        "missing_feedback",
    ],
)
def test_refuse_hold_before_first_command(robot, fault, monkeypatch):
    robot.status.mode_feedback = 6
    match fault:
        case "disabled":
            robot.foc[6] = 0
        case "fault":
            robot.foc[3] |= 1
        case "limit":
            robot.angles[3] = 3.0
        case "nan":
            robot.angles[0] = math.nan
        case "short":
            robot.angles.pop()
        case "stale_group":
            robot.group_delay = 1
        case "estop":
            robot.status.arm_status = 1
        case "teaching":
            robot.status.teach_status = 1
        case "wrong_firmware":
            robot.version = "1.12"
        case "not_can":
            robot.status.ctrl_mode = 0
        case "unknown_motion":
            robot.status.mode_feedback = 6
            robot.status.motion_status = 255
        case "unfinished_trajectory":
            robot.status.mode_feedback = 1
            robot.status.motion_status = 1
        case "moving":
            read = robot.get_joint_angles

            def moving():
                robot.angles[1] += 0.03
                return read()

            monkeypatch.setattr(robot, "get_joint_angles", moving)
        case "missing_feedback":
            monkeypatch.setattr(robot, "get_arm_status", lambda: None)
    with pytest.raises(ArmNotReady):
        hold_current(CHANNEL, "v111", 0.2)
    assert not robot.sent and not robot.connected
    with control_lock(CHANNEL):
        pass


def test_failure_during_hold_releases_control(robot, monkeypatch):
    robot.status.mode_feedback = 6
    send = robot.move_mit

    def drop(**command):
        send(**command)
        if len(robot.sent) == 7:
            robot.send_bus.failed = True

    monkeypatch.setattr(robot, "move_mit", drop)
    with pytest.raises(ArmNotReady, match="丢帧"):
        hold_current(CHANNEL, "v111", 0.2)
    assert len(robot.sent) == 7 and not robot.connected
    with control_lock(CHANNEL):
        pass


def test_hold_cannot_switch_mode_implicitly(robot):
    robot.status.mode_feedback = 1
    with pytest.raises(ArmNotReady, match="MOVE_MIT"):
        hold_current(CHANNEL, "v111", 1.0)
    assert not robot.connected
    assert not robot.sent and not robot.auto_mit


def test_cli_hold_is_explicit(robot):
    robot.status.mode_feedback = 6
    args = ["arm", "hold", "--channel", CHANNEL, "--firmware", "v111"]
    for extras in ([], ["--exec"], ["--execute", "--duration", "nan"]):
        with pytest.raises(SystemExit) as exc:
            main(args + extras)
        assert exc.value.code == 2
        assert not robot.sent and not robot.reads
    assert main([*args, "--execute", "--duration", "0.2"]) == 0
    assert robot.sent and not robot.connected


@pytest.mark.parametrize("fault", ["drift", "mode", "feedback"])
def test_hold_aborts_on_lost_feedback_mode_or_excess_drift(robot, monkeypatch, fault):
    robot.status.mode_feedback = 6
    send = robot.move_mit

    def change(**command):
        send(**command)
        if len(robot.sent) == 14:
            if fault == "drift":
                robot.angles[2] += 0.2
            elif fault == "mode":
                robot.status.mode_feedback = 1
            else:
                robot.group_delay = 2

    monkeypatch.setattr(robot, "move_mit", change)
    with pytest.raises(ArmNotReady):
        hold_current(CHANNEL, "v111", 0.4)
    assert len(robot.sent) == 14 and not robot.connected
