"""通过实际 HTTP、文件、锁、运动和串口协议验证回放。SDK 和串口均为内存设备。"""

import json
import math
import time
from threading import Event
from unittest.mock import Mock

import pytest
from fastapi.testclient import TestClient

from vla_datacenter.api.app import create_app
from vla_datacenter.drivers.arm.nero import sdk, state
from vla_datacenter.runtime import Runtime
from vla_datacenter.runtime.arm import feedback as joints
from vla_datacenter.runtime.resources import Conflict
from vla_datacenter.utils.control_lock import control_lock, observe_control_lock

from ..gripper.test_gripper_2080 import _DISABLE, _GRIP, _OPEN
from ..gripper.test_gripper_2080 import station as station
from ..runtime.test_collection import Pair, _feedback, action, shadow, until

ID = "20261228T090148Z-4192bc75a1"
URL = "/api/replay"
START = {"session_id": ID, "confirmed": True}


def record(root, angles, grips=None):
    folder = root / ID
    folder.mkdir(parents=True)
    manifest = dict(
        format=1,
        session=ID,
        started_ns=0,
        ended_ns=len(angles) * 21000000,
        status="complete",
        samples=len(angles),
        units={"joints": "rad"},
        target_hz=50,
    )
    (folder / "manifest.json").write_text(json.dumps(manifest))
    with (folder / "samples.jsonl").open("w") as out:
        for i, value in enumerate(angles):
            grip = grips[i] if grips else False
            sample = {
                "time_ns": i * 21000000,
                "joints": {"left": [value] + [0] * 6, "right": [1] * 7},
                "gripper": {
                    "mode": "follow",
                    "grip_requested": bool(grip),
                    "release_pending": grip is None,
                    "follower_goal": 4095,
                },
            }
            print(json.dumps(sample), file=out)
    return folder


@pytest.fixture
def rig(tmp_path, monkeypatch, robot, station):
    root = tmp_path / "recordings"
    monkeypatch.setenv("VLA_DATA_DIR", str(root))
    robot.version = "1.23"
    robot.status.motion_status = 1
    robot.angles = [0.0] * 7
    robot.clock = time
    monkeypatch.setattr(state, "time", time)
    send = robot.move_mit

    def move(**command):
        send(**command)
        robot.angles[command["joint_index"] - 1] = command["p_des"]

    robot.move_mit = move
    factory = Mock(return_value=robot)
    monkeypatch.setattr(sdk, "_create_robot", factory)
    monkeypatch.setattr(joints, "read_feedback", _feedback)
    app = create_app(runtime_factory=lambda: Runtime(pair_factory=Pair))
    with TestClient(app) as client:
        runtime = client.app_state["runtime"]
        yield client, root, runtime, robot, station.port
    assert not robot.connected
    assert observe_control_lock(runtime.arm_manager.left.config.channel) == (
        False,
        None,
    )
    assert all(
        c.args[0] == runtime.arm_manager.left.config.channel
        for c in factory.call_args_list
    )
    station.sdk.init_effector.assert_not_called()


def wait_for(client, *states):
    deadline = time.monotonic() + 4
    while time.monotonic() < deadline:
        task = client.get(URL).json()
        if task["state"] in states:
            return task
        if task["state"] in ("completed", "stopped", "failed"):
            pytest.fail(str(task))
        time.sleep(0.01)
    pytest.fail(f"回放未及时进入 {states}")


def start(client):
    response = client.post(URL + "/start", json=START)
    assert response.status_code == 202, response.json()
    return response.json()["job_id"]


def test_play_only_left_and_finish_gripping(rig):
    client, root, runtime, robot, port = rig
    angles = [0.06, 0.06, 0.07, 0.08, 0.09, 0.10, 0.11, 0.12, 0.12, 0.13, 0.13, 0.14]
    grips = [
        False,
        True,
        True,
        None,
        None,
        False,
        False,
        False,
        False,
        False,
        False,
        True,
    ]
    record(root, angles, grips)
    job = start(client)
    reply = wait_for(client, "completed")
    assert reply == dict(
        state="completed",
        session_id=ID,
        job_id=job,
        sent=len(angles),
        total=len(angles),
        error=None,
    )
    assert robot.auto_mit is False and robot.status.mode_feedback == 1
    commands = robot.sent
    assert [c["joint_index"] for c in commands] == list(range(1, 8)) * (
        len(commands) // 7
    )
    assert all(c["p_des"] == 0 for c in commands if c["joint_index"] != 1)
    j1 = [c["p_des"] for c in commands[::7]]
    # 低速过渡到首帧，之后每帧恰好一次，末尾不自动持位或回 HOME。
    advance, played = j1[: -len(angles)], j1[-len(angles) :]
    assert advance[0] == 0 and advance[-1] == angles[0]
    assert all(
        0 <= b - a <= math.radians(15) / 50 for a, b in zip(advance, advance[1:])
    )
    assert played == angles
    assert port.writes[-5:] == [_OPEN, _GRIP, _DISABLE, _OPEN, _GRIP]
    assert port.reg[40] == 1 and not port.is_open
    assert runtime.data_manager.get_recording(ID).can_delete
    assert not runtime.motion_manager.replaying
    assert client.post(URL + "/stop", json={"job_id": job}).status_code == 409


def test_requires_exact_confirmation_and_valid_archive(rig):
    client, root, _, robot, port = rig
    assert client.get(URL).json()["state"] == "idle"
    for patch, code in (
        ({"confirmed": False}, 409),
        ({"confirmed": 1}, 422),
        ({"target": [0] * 7}, 422),
        ({"session_id": "../x"}, 422),
        ({}, 404),
    ):
        assert client.post(URL + "/start", json=START | patch).status_code == code
    assert (
        client.post(
            URL + "/start", json=START, headers={"Origin": "https://other"}
        ).status_code
        == 403
    )
    assert client.get(URL + "?x=1").status_code == 400
    folder = record(root, [0.0, 0.01])
    (folder / "samples.jsonl").write_text("{}\n")
    assert client.post(URL + "/start", json=START).status_code == 422
    sdk._create_robot.assert_not_called()
    assert not robot.sent and not port.writes


def test_stop_is_bound_to_job_and_excludes_other_commands(rig):
    client, root, runtime, robot, port = rig
    record(root, [0.0] * 250, [True] * 250)
    channel = runtime.arm_manager.left.config.channel
    with control_lock(channel):
        assert client.post(URL + "/start", json=START).status_code == 409
    assert runtime.data_manager.get_recording(ID).can_delete
    with runtime.resource_manager.manual_arm():
        assert client.post(URL + "/start", json=START).status_code == 409
    with control_lock(runtime.arm_manager.right.config.channel):
        job = start(client)
        wait_for(client, "running")
        occupied = client.get("/api/collection/state").json()
        assert occupied["state"] == "replaying"
        assert occupied["control"]["left"]["owned"]
        assert not occupied["control"]["right"]["owned"]
        assert not runtime.data_manager.get_recording(ID).can_delete
        with pytest.raises(Conflict, match="回放"):
            runtime.data_manager.delete([ID], confirmed=True)
        with pytest.raises(Conflict, match="回放"):
            runtime.gripper_manager.calibration.start(confirmed=True)
        with pytest.raises(Conflict):
            runtime.motion_manager.start_shadow(confirmed=True)
        with pytest.raises(Conflict):
            runtime.motion_manager.return_home(confirmed=True, revision="0" * 64)
        assert client.post(URL + "/start", json=START).status_code == 409
        assert client.post(URL + "/stop", json={"job_id": "0" * 32}).status_code == 409
        assert client.post(URL + "/stop", json={"job_id": job}).status_code == 202
        result = wait_for(client, "stopped")
    assert result["sent"] < result["total"] and result["error"] is None
    assert not robot.connected and not port.is_open
    assert runtime.data_manager.get_recording(ID).can_delete
    assert client.get("/api/collection/state").json()["state"] == "idle"


def test_stale_stop_cannot_interrupt_shadow_or_next_replay(rig):
    client, root, runtime, _, _ = rig
    motion = runtime.motion_manager
    record(root, [0.0] * 250)
    old = start(client)
    assert motion.replaying
    assert action(client, "shadow_off") == 409
    motion.stop_replay(old)
    stopped = wait_for(client, "stopped")

    shadow(client)
    assert not motion.replaying and motion.replay_status() == stopped
    assert client.post(URL + "/start", json=START).status_code == 409
    assert client.post(URL + "/stop", json={"job_id": old}).status_code == 409
    assert motion.following
    assert action(client, "shadow_off") == 202
    until(client, lambda s: s["shadow"]["state"] == "off")

    new = start(client)
    assert new != old
    assert client.post(URL + "/stop", json={"job_id": old}).status_code == 409
    assert wait_for(client, "running")["job_id"] == new
    motion.stop_replay(new)
    assert wait_for(client, "stopped")["job_id"] == new


@pytest.mark.parametrize(("last", "message"), [(1.6, "限位"), (0.05, "跳变")])
def test_late_bad_frame_blocks_entire_run_before_motion(rig, last, message):
    client, root, _, robot, port = rig
    record(root, [0.0] * 20 + [last])
    start(client)
    result = wait_for(client, "failed")
    assert "21" in result["error"] and message in result["error"]
    assert not robot.sent and not port.writes


def test_feedback_fault_during_stream_stops_without_release(rig):
    client, root, _, robot, port = rig
    record(root, [0.0] * 20 + [0.02] * 50, [True] * 70)
    move = robot.move_mit

    def lose_feedback(**command):
        move(**command)
        if command["p_des"] == 0.02:
            robot.group_delay = 0.3

    robot.move_mit = lose_feedback
    start(client)
    result = wait_for(client, "failed")
    assert "过期" in result["error"] and result["sent"] == 21
    assert port.writes[-1] == _GRIP and port.reg[40] == 1


def test_shutdown_during_approach_prevents_first_frame(rig):
    client, root, runtime, robot, port = rig
    record(root, [1.0] * 100, [True] * 100)
    moved = Event()
    move = robot.move_mit

    def signal(**command):
        move(**command)
        if command["p_des"] > 0:
            moved.set()

    robot.move_mit = signal
    start(client)
    assert moved.wait(2)
    runtime.close()
    task = runtime.motion_manager.replay_status()
    assert task["state"] == "stopped" and task["sent"] == 0
    assert not robot.connected and not port.is_open
    assert _GRIP not in port.writes


def test_lost_lease_during_frame_stops_before_next_axis(rig, tmp_path):
    client, root, runtime, robot, port = rig
    record(root, [0.0, 0.01, 0.02])
    move = robot.move_mit

    def lose_lock(**command):
        move(**command)
        if command["p_des"] == 0.01:
            lock = tmp_path / f"{runtime.arm_manager.left.config.channel}.lock"
            lock.rename(lock.with_suffix(".moved"))

    robot.move_mit = lose_lock
    start(client)
    task = wait_for(client, "failed")
    assert task["sent"] == 1 and "控制锁" in task["error"]
    assert robot.sent[-1]["joint_index"] == 1
    assert port.writes[-1] == _OPEN


def test_gripper_startup_failure_stops_before_approach(rig):
    client, root, _, robot, port = rig
    port.obstruct_open = True
    record(root, [0.2, 0.21])
    start(client)
    failed = wait_for(client, "failed")
    assert failed["sent"] == 0 and "负载" in failed["error"]
    assert all(command["p_des"] == 0 for command in robot.sent)
    assert port.writes[-2:] == [_OPEN, _DISABLE]


def test_failed_worker_launch_frees_data_and_control(rig, monkeypatch):
    client, root, runtime, _, _ = rig
    record(root, [0.0])
    with monkeypatch.context() as m:
        thread = Mock()
        thread.return_value.start.side_effect = RuntimeError("模拟线程异常")
        m.setattr("vla_datacenter.runtime.motion.manager.Thread", thread)
        assert client.post(URL + "/start", json=START).status_code == 503
    assert not runtime.motion_manager.replaying
    assert runtime.data_manager.get_recording(ID).can_delete
    start(client)
    assert wait_for(client, "completed")["sent"] == 1
