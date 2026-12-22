"""双臂与夹爪联调，仅替换 SDK、串口和时钟。"""

import json
import math
import os
from pathlib import Path
from threading import Event
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from test_gripper_2080 import ManagedLink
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


def test_managed_home_in_shadow_keeps_serial_and_rechecks_alignment(rig, monkeypatch):
    clock = rig.left.clock
    link = ManagedLink()
    serial = Mock(return_value=link)
    monkeypatch.setattr(st3215, "_serial", serial)
    monkeypatch.setattr(st3215, "time", clock)
    path = Path(os.environ["VLA_GRIPPER_CONFIG"])
    path.write_bytes(
        (Path(__file__).parents[1] / "configs/gripper_2080.json").read_bytes()
    )
    rig.master.msg.status_code = 0x40
    rig.master.msg.value = 56.438
    rig.master.move_gripper_deg = Mock()
    for robot in (rig.left, rig.right):
        robot.angles = [0.0] * 7

        def move(*, device=robot, send=robot.move_mit, **cmd):
            send(**cmd)
            device.angles[cmd["joint_index"] - 1] = cmd["p_des"]

        robot.move_mit = move
    pair = rig.pair
    pair.open()
    pair.prepare_shadow()
    for _ in range(200):
        pair.step()
        if link.commands:
            link.set_word(56, link.commands[-1])
            link.set_word(67, link.commands[-1])
        clock.sleep(0.04)
    assert pair.ready and link.reg[40]
    assert link.commands[0] == 2278 and link.commands[-1] == 2699
    before_home = link.commands.copy()
    springs = rig.master.move_gripper_deg.call_count
    assert springs > 0
    pair.home([4.0] + [0.0] * 6, [0.0] * 7, Event(), resume_shadow=True)
    assert rig.left.angles[0] == rig.right.angles[0] == pytest.approx(math.radians(4))
    assert not link.closed and not link.reg[40] and not pair.ready
    for _ in range(125):
        pair.step()
        assert not pair.ready and not link.reg[40]
        clock.sleep(0.04)
    assert rig.master.move_gripper_deg.call_count == springs
    clock.sleep(0.01)
    for _ in range(3):
        pair.step()
        clock.sleep(0.04)
    assert pair.ready and link.reg[40] and link.commands == [*before_home, 2699]
    assert rig.master.move_gripper_deg.call_count == springs + 3
    serial.assert_called_once()
    rig.right.init_effector.assert_called_once_with("agx_gripper")
    pair.finish_shadow()
    assert link.closed and not link.reg[40]


def test_gripper_timeout_identifies_slow_arm_phase(rig, monkeypatch):
    pair = rig.pair
    clock = rig.left.clock
    pair.open()
    pair.prepare_shadow()
    pair.step()
    send = rig.left.move_mit

    def delayed_send(**command):
        if command["joint_index"] == 1:
            clock.sleep(0.059)
        send(**command)

    monkeypatch.setattr(rig.left, "move_mit", delayed_send)
    # 观察模式不增加采样，模拟左臂发送阻塞以核对诊断分段。
    clock.sleep(0.0434)
    with pytest.raises(RuntimeError, match=r"采样间隔 102\.4 ms") as error:
        pair.step()
    details = " ".join(error.value.__notes__)
    assert "关节读写 59.0 ms" in details
    assert "左臂发送 59.0 ms，右臂发送 0.0 ms" in details
    assert rig.links[0].closed and pair.gripper_snapshot is None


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
