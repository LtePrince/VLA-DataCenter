"""单臂人工初始化的中止条件。仅使用内存状态和假时钟。"""

import math
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from vla_datacenter.drivers.arm import ArmBusy, ArmNotReady, bringup
from vla_datacenter.drivers.arm.nero import NeroArm


@pytest.fixture
def arm(robot, monkeypatch):
    monkeypatch.setattr(bringup, "time", robot.clock)
    robot.clear_joint_error = Mock()
    robot.set_normal_mode = Mock()
    robot._MSG_MotorEnableDisableConfig = Mock()
    robot._send_msg = Mock()

    def switch(mode):
        assert mode == "mit" and not robot.auto_mit
        robot.status.ctrl_mode = 1
        robot.status.mode_feedback = 6

    robot.set_motion_mode = Mock(side_effect=switch)
    device = NeroArm("can_test", firmware="v111")
    device.open(manual_mode=False)
    try:
        yield device
    finally:
        device.close()


def test_static_web_unreached_holds_actual_pose_only(arm, robot):
    robot.status.ctrl_mode = 3
    robot.status.motion_status = 1
    arm.initialize("1.11")
    robot.set_normal_mode.assert_not_called()
    robot.clear_joint_error.assert_called_once_with()
    robot._send_msg.assert_not_called()
    robot.set_motion_mode.assert_called_once_with("mit")
    assert len(robot.sent) in (350, 357)
    for index, msg in enumerate(robot.sent):
        assert msg == dict(
            joint_index=index % 7 + 1,
            p_des=robot.angles[index % 7],
            kp=10,
            kd=0.8,
            t_ff=0,
            v_des=0,
        )


@pytest.mark.parametrize(
    "field,value,expected",
    [
        ("ctrl_mode", 2, "控制来源"),
        ("arm_status", 1, "控制器异常"),
        ("err_code", 1, "控制器异常"),
        ("teach_status", 1, "示教模式"),
        ("motion_status", 2, "执行状态未知"),
        ("mode_feedback", 255, "运动模式未知"),
    ],
)
def test_reject_unsafe_status_before_clear(arm, robot, field, value, expected):
    setattr(robot.status, field, value)
    with pytest.raises(ArmNotReady, match=expected):
        arm.initialize("1.11")
    robot.clear_joint_error.assert_not_called()
    robot._send_msg.assert_not_called()
    robot.set_motion_mode.assert_not_called()
    assert not robot.sent


def test_reject_mismatched_firmware_before_clear(arm, robot):
    with pytest.raises(ArmNotReady, match="固件"):
        arm.initialize("1.10")
    robot.clear_joint_error.assert_not_called()


def test_no_push_request_when_partial_feedback(arm, robot):
    robot.get_arm_status = lambda: None
    with pytest.raises(ArmNotReady, match="等待七轴反馈超时"):
        arm.initialize("1.11")
    robot.set_normal_mode.assert_not_called()
    robot.clear_joint_error.assert_not_called()


def test_reject_driver_fault_before_clear(arm, robot):
    robot.foc[5] = 0x41
    with pytest.raises(ArmNotReady, match="关节 6 驱动器报告故障"):
        arm.initialize("1.11")
    robot.clear_joint_error.assert_not_called()


def test_reject_stale_joint_before_clear(arm, robot):
    robot.group_delay = 0.2
    with pytest.raises(ArmNotReady, match="过期"):
        arm.initialize("1.11")
    robot.clear_joint_error.assert_not_called()


def test_reject_motion_before_enable(arm, robot):
    robot.foc[1] = 0
    robot.clear_joint_error.side_effect = lambda: robot.angles.__setitem__(1, 0.5)
    with pytest.raises(ArmNotReady, match="移动超过"):
        arm.initialize("1.11")
    robot._send_msg.assert_not_called()
    assert not robot.sent


def test_reject_moving_axis_with_same_angle(arm, robot, monkeypatch):
    parser = robot._parser
    parser.motor_state_3 = SimpleNamespace(
        timestamp=robot.clock.time(), msg=SimpleNamespace(velocity=-0.04)
    )
    monkeypatch.setattr(type(robot), "_parser", property(lambda _: parser))
    with pytest.raises(ArmNotReady, match="关节 3 尚未静止"):
        arm.initialize("1.11")
    robot.clear_joint_error.assert_not_called()


def test_partial_enable_never_enters_mit(arm, robot):
    robot.foc[0] = 0
    with pytest.raises(ArmNotReady, match="未确认七轴全部使能"):
        arm.initialize("1.11")
    robot._MSG_MotorEnableDisableConfig.assert_called_once_with(
        joint_index=8, enable_flag=2
    )
    robot._send_msg.assert_called_once()
    robot.set_motion_mode.assert_not_called()
    assert not robot.sent


def test_unconfirmed_mode_never_repeats_first_target(arm, robot):
    robot.set_motion_mode.side_effect = None
    with pytest.raises(ArmNotReady, match="未收到新的 CAN"):
        arm.initialize("1.11")
    assert len(robot.sent) == 7


@pytest.mark.parametrize("event", ["mode", "gap", "position", "lost_lock"])
def test_interrupted_hold_stops_immediately(arm, robot, monkeypatch, event):
    sleep = robot.clock.sleep

    def interrupt(seconds):
        sleep(seconds)
        if len(robot.sent) != 14:
            return
        if event == "mode":
            robot.status.mode_feedback = 1
        elif event == "gap":
            sleep(0.25)
        elif event == "position":
            robot.angles[0] += math.radians(6)
        else:
            monkeypatch.setenv("STELLAR_LOCK_DIR", "/lost")

    robot.clock.sleep = interrupt
    with pytest.raises(ArmBusy if event == "lost_lock" else ArmNotReady):
        arm.initialize("1.11")
    assert len(robot.sent) == 14


def test_delayed_sample_cannot_count_as_continuous_stillness(arm, robot):
    sleep = robot.clock.sleep
    robot.clock.sleep = lambda _: sleep(0.35)
    with pytest.raises(ArmNotReady, match="静止检查中断"):
        arm.initialize("1.11")
    robot.clear_joint_error.assert_not_called()
