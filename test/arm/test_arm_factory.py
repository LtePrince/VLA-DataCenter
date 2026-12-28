"""工厂只创建单臂对象，连接和控制锁由各实例管理。"""

from unittest.mock import Mock, call

import pytest

from vla_datacenter.drivers import gripper
from vla_datacenter.drivers.arm import Arm, ArmNotReady, ArmSample, create_arm
from vla_datacenter.drivers.arm.nero import sdk
from vla_datacenter.utils.control_lock import control_lock


def test_independent_arms_open_lazily(robot, monkeypatch, tmp_path):
    peer = type(robot)()
    create_robot = Mock(side_effect=[robot, peer])
    monkeypatch.setattr(sdk, "_create_robot", create_robot)
    left = create_arm("sim_left", firmware="v121")
    right = create_arm("sim_right", firmware="v111")
    assert isinstance(left, Arm) and isinstance(right, Arm)
    assert left is not right
    create_robot.assert_not_called()
    assert not list(tmp_path.iterdir())
    with control_lock("sim_left") as lease:
        with pytest.raises(ArmNotReady, match="控制权与当前机械臂通道不符"):
            right.open(lease=lease)
        left.open(lease=lease)
        right.open()
        try:
            assert create_robot.call_args_list == [
                call("sim_left", "v121"),
                call("sim_right", "v111"),
            ]
            assert isinstance(left.sample(), ArmSample)
            left.close()
            lease.verify()
            assert not robot.connected and peer.connected
            assert right.sample().angles == tuple(peer.angles)
        finally:
            left.close()
            right.close()
    assert not peer.connected and not robot.sent and not peer.sent


def test_master_gripper_requires_guard_and_connected_arm(robot, monkeypatch):
    maker = Mock()
    monkeypatch.setattr(gripper, "AgxGripper", maker, raising=False)
    arm = create_arm("sim_right", firmware="v111")
    check = Mock()
    with pytest.raises(ArmNotReady, match="未连接"):
        arm.create_master_gripper(check)
    arm.open()
    try:
        check.side_effect = RuntimeError("失锁")
        with pytest.raises(RuntimeError, match="失锁"):
            arm.create_master_gripper(check)
        maker.assert_not_called()
        check.side_effect = None
        assert arm.create_master_gripper(check) is maker.return_value
        maker.assert_called_once_with(robot, check)
    finally:
        arm.close()
    assert not robot.sent


def test_state_and_control_sample_have_distinct_readiness_requirements(robot):
    arm = create_arm("sim", firmware="v111")
    arm.open()
    try:
        robot.foc[2] = 0
        state = arm.read()
        assert state.enabled == (True, True, False, True, True, True, True)
        assert state.sample.angles == tuple(robot.angles)
        assert len(state.sample.angle_times) == 4
        with pytest.raises(ArmNotReady, match="关节 3 未使能"):
            arm.sample()
        robot.foc[2] = 0x40
        assert arm.sample() == state.sample
        assert not state.enabled[2]
        robot.get_arm_status = lambda: None
        assert arm.poll_state() is None
        assert arm.poll() is None
        with pytest.raises(ArmNotReady, match="七轴反馈中断"):
            arm.read()
        with pytest.raises(ArmNotReady, match="七轴反馈中断"):
            arm.sample()
    finally:
        arm.close()
    assert not robot.sent


def test_state_unknown_mode_is_a_driver_error(robot):
    arm = create_arm("sim", firmware="v111")
    arm.open()
    try:
        robot.status.mode_feedback = 0x2F
        with pytest.raises(ArmNotReady, match="运动模式未知"):
            arm.read()
    finally:
        arm.close()
