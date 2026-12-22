"""双臂与夹爪联调，仅替换 SDK、串口和时钟。"""

import json
import os
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from test_gripper_shadow import Link, Robot

from vla_datacenter.configs import get_arms
from vla_datacenter.drivers.arm import control, nero
from vla_datacenter.drivers.gripper import agx, st3215
from vla_datacenter.runtime import grippers, motion


@pytest.fixture
def rig(robot, monkeypatch, tmp_path):
    clock = robot.clock
    for module in (motion, agx, grippers):
        monkeypatch.setattr(module, "time", clock)
    monkeypatch.setattr(control, "_PROC", tmp_path)
    monkeypatch.setattr(motion, "_gravity", lambda: Mock(torque=lambda q: (0.0,) * 7))
    left, right = robot, type(robot)()
    right.clock = clock
    master = Robot(clock)
    left.init_effector = Mock(side_effect=AssertionError("左夹爪应走串口"))
    right.init_effector = Mock(return_value=master)
    devices = {}
    for side, arm in (("left", left), ("right", right)):
        config = get_arms()[side]
        arm.version = config.firmware_version
        arm.status.mode_feedback = 6
        devices[config.channel] = arm
    monkeypatch.setattr(
        nero, "_create_robot", lambda channel, firmware: devices[channel]
    )

    port = "/dev/serial/by-id/usb-sim"
    path = tmp_path / "gripper.json"
    path.write_text(json.dumps({"mode": "observe", "port": port, "servo_id": 1}))
    path.chmod(0o600)
    monkeypatch.setenv("VLA_GRIPPER_CONFIG", str(path))
    links = []

    def serial(name):
        assert name == port and left.connected and right.connected
        for channel in devices:
            assert control.observe_control_lock(channel) == (True, os.getpid())
        links.append(Link())
        return links[-1]

    monkeypatch.setattr(st3215, "_serial", serial)
    pair = motion.MotionPair()
    try:
        yield SimpleNamespace(
            pair=pair, left=left, right=right, master=master, links=links
        )
    finally:
        pair.close()
    assert pair.gripper_snapshot is None
    assert all(link.closed and not link.commands for link in links)
    for channel, device in devices.items():
        assert not device.connected
        assert control.observe_control_lock(channel) == (False, None)


def test_observe_reopens_serial_and_reuses_right_sdk(rig):
    pair = rig.pair
    pair.open()
    assert not rig.links
    rig.right.init_effector.assert_not_called()
    for cycle in (1, 2):
        rig.master.msg.value = 50 + cycle
        pair.prepare_shadow()
        assert len(rig.links) == cycle and not rig.links[-1].closed
        assert pair.gripper_snapshot is None
        rig.links[-1].set_word(56, 2200 + cycle)
        pair.step()
        snapshot = pair.gripper_snapshot
        assert snapshot["mode"] == "observe" and snapshot["command_count"] is None
        assert snapshot["master_deg"] == 50 + cycle
        assert snapshot["follower_count"] == 2200 + cycle
        snapshot.clear()
        assert pair.gripper_snapshot["master_deg"] == 50 + cycle
        if cycle == 1:
            pair.finish_shadow()
            assert rig.links[-1].closed and pair.gripper_snapshot is None
            assert rig.left.connected and rig.right.connected
    rig.left.init_effector.assert_not_called()
    rig.right.init_effector.assert_called_once_with("agx_gripper")


@pytest.mark.parametrize("fault", ["master", "follower"])
def test_gripper_failure_clears_snapshot_and_stops_both_arms(rig, fault):
    pair = rig.pair
    pair.open()
    pair.prepare_shadow()
    pair.step()
    assert pair.gripper_snapshot is not None
    if fault == "master":
        rig.master.msg.mode = "width"
    else:
        rig.links[0].error = True
    rig.left.clock.sleep(0.04)
    with pytest.raises(RuntimeError, match="夹爪"):
        pair.step()
    assert rig.links[0].closed and pair.gripper_snapshot is None
    sent = len(rig.left.sent), len(rig.right.sent)
    with pytest.raises(RuntimeError):
        pair.step()
    assert sent == (len(rig.left.sent), len(rig.right.sent))
