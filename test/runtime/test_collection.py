"""HTTP 到持锁线程、相机快照和文件的离线集成测试。"""

import json
import math
import time
from contextlib import ExitStack
from dataclasses import replace
from threading import Event
from unittest.mock import Mock

import pytest
from fastapi.testclient import TestClient

from vla_datacenter.api.app import create_app
from vla_datacenter.configs import get_arms
from vla_datacenter.configs.home import CAMDOWN
from vla_datacenter.drivers.arm import ArmSample, FeedbackUnavailable
from vla_datacenter.runtime import Runtime, resources
from vla_datacenter.runtime.arm import feedback as joints
from vla_datacenter.runtime.collection.recording import Recording
from vla_datacenter.runtime.motion import manager as motion_manager
from vla_datacenter.runtime.motion.gravity import Gravity
from vla_datacenter.types.arm import DriverFlags, Feedback, Joint
from vla_datacenter.types.frames import CameraFrame, StreamFrame
from vla_datacenter.utils import control_lock as control
from vla_datacenter.utils.control_lock import control_lock

URL = "/api/collection/"
CHANNELS = {side: arm.channel for side, arm in get_arms().items()}


def _feedback(channel, profile):
    flags = DriverFlags(*([False] * 7))
    return Feedback(
        timestamp=time.time(),
        joints=tuple(
            Joint(i, 0.0, 0.0, 0.0, True, 24, 30, 30, 0, 0, flags) for i in range(1, 8)
        ),
        position_m=None,
        orientation_rad=None,
        control_mode="CAN_CTRL",
        mode_feedback="MOVE_MIT",
        arm_status="NORMAL",
        motion_status="REACH_TARGET_POS_FAILED",
        teach_status="DISABLED",
        error_code=0,
    )


class Preview:
    on = False
    stale = False

    def start(self):
        self.on = True

    def stop(self):
        self.on = False

    def status(self):
        return dict(
            enabled=True, user_on=self.on, wrist=self.on, gemini=self.on, error=None
        )

    def frames(self):
        if not self.on:
            return {}
        stamp = time.time_ns() - self.stale * 10**9
        return {
            "wrist": CameraFrame(stamp, (StreamFrame("wrist", "jpeg", b"a"),)),
            "gemini": CameraFrame(
                stamp,
                (
                    StreamFrame("gemini", "jpeg", b"b"),
                    StreamFrame("depth", "png", b"c", 123),
                ),
            ),
        }

    def mjpeg(self, name):
        yield name.encode()


class Pair:
    ready = True
    gripper_snapshot = {"master_deg": 10}

    def __init__(self):
        self.steps = []
        self.fail = Event()
        self.stack = ExitStack()

    def reserve(self):
        self.stack.enter_context(control.control_session(*CHANNELS.values()))

    def open(self):
        self.steps.append("open")

    def prepare_shadow(self):
        self.steps.append("prepare")

    def step(self):
        if self.fail.is_set():
            raise RuntimeError("控制锁已丢失")

    def home(self, goal, via, stop, *, resume_shadow=False):
        if resume_shadow:
            self.steps.append("pause")
        self.steps.append((goal, via))
        if resume_shadow:
            self.steps.append("resume")

    def finish_shadow(self):
        self.steps.append("finish")

    def close(self):
        self.stack.close()
        self.steps.append("close")

    def snapshot(self):
        return {"left": [0.1] * 7, "right": [0.2] * 7}

    def feedback_snapshot(self):
        joints = self.snapshot()
        return {
            "left": ArmSample(
                tuple(joints["left"]), 10.5, (10.1, 10.2, 10.3, 10.4), 10.0, "MOVE_MIT"
            ),
            "right": ArmSample(
                tuple(joints["right"]), 20.5, (20.1, 20.2, 20.3, 20.4), 20.0, "MOVE_MIT"
            ),
        }


@pytest.fixture
def rig(tmp_path, monkeypatch):
    monkeypatch.setenv("VLA_DATA_DIR", str(tmp_path / "data"))
    monkeypatch.setenv("STELLAR_LOCK_DIR", str(tmp_path / "locks"))
    monkeypatch.setenv("VLA_HOME_FILE", str(tmp_path / "home.json"))
    monkeypatch.setattr(control, "_PROC", tmp_path)
    monkeypatch.setattr(joints, "read_feedback", _feedback)
    pair, preview = Pair(), Preview()
    app = create_app(
        runtime_factory=lambda: Runtime(cameras=preview, pair_factory=lambda: pair)
    )
    with TestClient(app) as client:
        yield client, pair, preview, tmp_path / "data"


def action(client, name, confirmed=True, session=None, **extra):
    return client.post(
        URL + "actions/" + name,
        json={
            "confirmed": confirmed,
            "session": session,
            **extra,
        },
    ).status_code


def until(client, predicate):
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        state = client.get(URL + "state").json()
        if predicate(state):
            return state
        time.sleep(0.01)
    raise AssertionError(state)


def shadow(client):
    assert action(client, "shadow_on") == 202
    state = until(client, lambda s: s["shadow"]["state"] == "on")
    assert state["sdk_auto_motion_mode"] is False
    assert all(v["owned"] for v in state["control"].values())


def _live_grip(monkeypatch, phase):
    sample = dict(
        follower_mm=76.2,
        follower_load=36,
        follower_torque_limit=200,
        follower_phase=phase,
    )

    def snapshot(_pair):
        return {"follower_timestamp": time.time(), **sample}

    monkeypatch.setattr(Pair, "gripper_snapshot", property(snapshot))
    return sample


def test_grip_snapshot_tracks_fresh_feedback_and_clears_on_error(rig, monkeypatch):
    client, pair, _, _ = rig
    sample = _live_grip(monkeypatch, "following")
    shadow(client)
    for phase in ("following", "tightening", "holding"):
        sample["follower_phase"] = phase
        expected = dict(width_mm=76.2, load=36, torque_limit=200, phase=phase)
        until(client, lambda s: s["shadow"]["follower_grip"] == expected)
    pair.fail.set()
    state = until(client, lambda s: s["state"] == "error")
    assert state["shadow"]["follower_grip"] is None


@pytest.mark.parametrize(
    "changes",
    [
        {"follower_timestamp": 0},
        {"follower_timestamp": float("inf")},
        {"follower_phase": None},
        {"follower_phase": "unknown"},
        {"follower_mm": float("nan")},
        {"follower_load": None},
        {"follower_torque_limit": None},
    ],
)
def test_missing_or_invalid_grip_hidden(rig, monkeypatch, changes):
    client, _, _, _ = rig
    _live_grip(monkeypatch, "following").update(changes)
    shadow(client)
    assert client.get(URL + "state").json()["shadow"]["follower_grip"] is None


def test_stop_during_opening_wins_over_concurrent_ready(rig, monkeypatch):
    client, pair, _, _ = rig
    _live_grip(monkeypatch, "opening")
    started, ready, finishing, done = Event(), Event(), Event(), Event()

    def get_ready(_pair):
        started.set()
        assert ready.wait(3)
        return True

    def finish():
        finishing.set()
        assert done.wait(3)

    monkeypatch.setattr(Pair, "ready", property(get_ready))
    monkeypatch.setattr(pair, "finish_shadow", finish)
    try:
        assert action(client, "shadow_on") == 202
        assert started.wait(2)
        status = client.get(URL + "state").json()["shadow"]
        assert status["state"] == "starting"
        assert status["follower_grip"]["phase"] == "opening"
        assert action(client, "shadow_off", confirmed=False) == 409
        assert action(client, "start") == 409
        assert action(client, "shadow_off") == 202
        ready.set()
        assert finishing.wait(2)
        status = client.get(URL + "state").json()["shadow"]
        assert status["state"] == "stopping" and status["follower_grip"] is None
        assert action(client, "shadow_off") == 409
    finally:
        ready.set()
        done.set()
    state = until(client, lambda s: s["shadow"]["state"] == "off")
    assert not state["error"] and state["shadow"]["follower_grip"] is None
    assert pair.steps == ["open", "prepare", "close"]


def test_no_side_effects_and_confirmation(rig):
    client, pair, preview, folder = rig
    state = client.get(URL + "state").json()
    assert state["state"] == "idle"
    assert state["shadow"]["follower_grip"] is None
    assert state["sdk_auto_motion_mode"] is False
    assert action(client, "shadow_on", sdk_auto_motion_mode=True) == 422
    assert client.get(URL + "cameras/wrist").status_code == 503
    assert client.get(URL + "cameras/left").status_code == 422
    assert action(client, "start") == 409
    assert action(client, "shadow_on", False) == 409
    assert action(client, "return_home", revision="a" * 64) == 409
    assert action(client, "shadow_on", force=True) == 422
    assert action(client, "invalid") == 422
    assert (
        client.post(
            URL + "actions/preview_on",
            headers={"Origin": "http://other"},
            json={"session": None, "confirmed": True},
        ).status_code
        == 403
    )
    assert not preview.on and not pair.steps and not folder.exists()


@pytest.mark.parametrize("channel", CHANNELS.values())
def test_conflict_before_hardware(rig, channel):
    client, pair, _, _ = rig
    revision = client.get(URL + "home").json()["revision"]
    with control_lock(channel):
        state = client.get(URL + "state").json()
        assert not any(arm["owned"] for arm in state["control"].values())
        assert action(client, "shadow_on") == 409
        assert action(client, "return_home", revision=revision) == 409
        assert not pair.steps


def test_start_never_queues_behind_another_command(rig):
    client, pair, _, _ = rig
    with client.app_state["runtime"].resource_manager.command():
        assert action(client, "shadow_on") == 409
    assert not pair.steps


@pytest.mark.parametrize("name", ["shadow_on", "return_home"])
def test_conflict_fails_before_worker_starts(rig, monkeypatch, name):
    client, pair, _, _ = rig
    check = Mock(side_effect=control.ArmBusy("旧控制程序正在运行"))
    monkeypatch.setattr(control, "check_old_controllers", check)
    args = (
        {}
        if name == "shadow_on"
        else {"revision": client.get(URL + "home").json()["revision"]}
    )
    assert action(client, name, **args) == 409
    check.assert_called_once()
    assert not pair.steps
    state = client.get(URL + "state").json()
    assert state["shadow"]["state"] == "off" and state["state"] == "idle"
    assert all(item["held"] is False for item in state["control"].values())


def test_failed_worker_launch_releases_both_locks(rig, monkeypatch):
    client, pair, _, _ = rig
    worker = Mock()
    worker.start.side_effect = RuntimeError("无法创建运动线程")
    with monkeypatch.context() as patch:
        patch.setattr(motion_manager, "Thread", Mock(return_value=worker))
        assert action(client, "shadow_on") == 503
    assert pair.steps == ["close"]
    state = client.get(URL + "state").json()
    assert state["shadow"]["state"] == "off"
    assert all(item["held"] is False for item in state["control"].values())
    shadow(client)


def test_lock_taken_during_feedback_prevents_start(rig, monkeypatch):
    client, pair, _, _ = rig
    with ExitStack() as stack:

        def feedback(channel, profile):
            if channel == CHANNELS["right"]:
                stack.enter_context(control_lock(CHANNELS["left"]))
            return _feedback(channel, profile)

        monkeypatch.setattr(joints, "read_feedback", feedback)
        assert action(client, "shadow_on") == 409
    assert not pair.steps


@pytest.mark.parametrize(
    ("fault", "reason"),
    [
        ("offline", "反馈不可用"),
        ("stale", "过期"),
        ("missing", "缺少控制器反馈"),
        ("source", "CAN"),
        ("mode", "MOVE_MIT"),
        ("teach", "示教"),
        ("status", "控制器异常"),
        ("error", "错误码 4"),
        ("disabled", "未使能"),
        ("missing_driver", "驱动反馈"),
        ("driver_error", "驱动器异常"),
        ("limit", "超出工作限位"),
    ],
)
def test_startup_conditions_reject_before_launch(rig, monkeypatch, fault, reason):
    client, pair, _, _ = rig

    def faulty(channel, profile):
        sample = _feedback(channel, profile)
        if channel != CHANNELS["right"]:
            return sample
        if fault == "offline":
            raise FeedbackUnavailable("offline")
        joint = sample.joints[0]
        faults = {
            "stale": dict(timestamp=sample.timestamp - 0.2),
            "missing": dict(arm_status=None),
            "source": dict(control_mode="ETHERNET_CONTROL_MODE"),
            "mode": dict(mode_feedback="MOVE_J"),
            "teach": dict(teach_status="ENABLED"),
            "status": dict(arm_status="ESTOP"),
            "error": dict(error_code=4),
        }
        if fault in faults:
            return replace(sample, **faults[fault])
        driver = {
            "disabled": dict(enabled=False),
            "missing_driver": dict(flags=None),
            "driver_error": dict(flags=replace(joint.flags, stall=True)),
            "limit": dict(position_rad=math.nan),
        }
        return replace(
            sample, joints=(replace(joint, **driver[fault]), *sample.joints[1:])
        )

    monkeypatch.setattr(joints, "read_feedback", faulty)
    revision = client.get(URL + "home").json()["revision"]
    for name in ("shadow_on", "return_home"):
        body = dict(session=None, confirmed=True)
        if name == "return_home":
            body["revision"] = revision
        response = client.post(URL + "actions/" + name, json=body)
        assert response.status_code == 409
        message = response.json()["detail"]
        assert "右臂" in message and reason in message
    assert not pair.steps
    assert client.get(URL + "state").json()["state"] == "idle"
    assert action(client, "preview_on") == 202
    assert action(client, "preview_off") == 202


def test_left_unreached_j_allows_home_shadow_and_recording(rig, monkeypatch):
    client, pair, _, _ = rig

    def feedback(channel, profile):
        data = _feedback(channel, profile)
        if channel == CHANNELS["left"]:
            return replace(data, mode_feedback="MOVE_J")
        return data

    monkeypatch.setattr(joints, "read_feedback", feedback)
    revision = client.get(URL + "home").json()["revision"]
    assert action(client, "return_home", revision=revision) == 202
    until(client, lambda s: s["state"] == "idle")
    assert pair.steps == ["open", (CAMDOWN.home_deg, CAMDOWN.via_deg), "close"]
    shadow(client)
    assert action(client, "preview_on") == 202
    assert action(client, "start") == 202
    session = until(client, lambda s: s["ep"] >= 1)["session"]
    assert action(client, "stop", session=session) == 202
    until(client, lambda s: s["session"] is None)


@pytest.mark.parametrize(
    "angle,allowed", [(122.161, True), (-57, True), (123.01, False)]
)
def test_only_standalone_home_accepts_start_in_margin(rig, monkeypatch, angle, allowed):
    client, pair, _, _ = rig

    def feedback(channel, profile):
        sample = _feedback(channel, profile)
        if channel != CHANNELS["left"]:
            return sample
        axes = list(sample.joints)
        axes[3] = replace(axes[3], position_rad=math.radians(angle))
        return replace(sample, joints=tuple(axes), mode_feedback="MOVE_J")

    revision = client.get(URL + "home").json()["revision"]
    with monkeypatch.context() as patch:
        patch.setattr(joints, "read_feedback", feedback)
        status = client.get("/api/arms/left/joints").json()
        assert status["startup_issue"] == status["mode_issue"] == "J4 角度超出工作限位"
        assert (status["home_issue"] is None) == allowed
        assert action(client, "shadow_on") == 409
        assert action(client, "return_home", revision=revision) == (
            202 if allowed else 409
        )
        until(client, lambda s: s["state"] == "idle")
        assert pair.steps == (
            ["open", (CAMDOWN.home_deg, CAMDOWN.via_deg), "close"] if allowed else []
        )

    shadow(client)
    monkeypatch.setattr(joints, "read_feedback", feedback)
    assert action(client, "return_home", revision=revision, resume_shadow=True) == 409
    assert action(client, "shadow_off") == 202
    until(client, lambda s: s["shadow"]["state"] == "off")


def test_alignment_required_only_for_shadow(rig, monkeypatch):
    client, pair, _, _ = rig

    def offset(channel, profile):
        sample = _feedback(channel, profile)
        if channel == CHANNELS["left"]:
            last = replace(sample.joints[-1], position_rad=math.radians(3.1))
            return replace(sample, joints=(*sample.joints[:-1], last))
        return sample

    monkeypatch.setattr(joints, "read_feedback", offset)
    response = client.post(
        URL + "actions/shadow_on", json={"session": None, "confirmed": True}
    )
    assert response.status_code == 409
    assert response.json()["detail"] == "运动后跟随误差大于 3°，请回 HOME 校正"
    assert not pair.steps
    revision = client.get(URL + "home").json()["revision"]
    assert action(client, "return_home", revision=revision) == 202
    until(client, lambda s: s["state"] == "idle")
    assert pair.steps[0] == "open"


def test_recheck_feedback_before_recording_but_never_on_stop(rig, monkeypatch):
    client, pair, _, folder = rig
    shadow(client)
    assert action(client, "preview_on") == 202

    def web(channel, profile):
        return replace(
            _feedback(channel, profile), control_mode="ETHERNET_CONTROL_MODE"
        )

    monkeypatch.setattr(joints, "read_feedback", web)
    revision = client.get(URL + "home").json()["revision"]
    assert action(client, "return_home", revision=revision, resume_shadow=True) == 409
    assert action(client, "start") == 409
    assert not folder.exists()
    monkeypatch.setattr(joints, "read_feedback", _feedback)
    assert action(client, "start") == 202
    sid = until(client, lambda s: s["ep"] >= 1)["session"]
    monkeypatch.setattr(joints, "read_feedback", web)
    assert action(client, "stop", session=sid) == 202
    until(client, lambda s: s["session"] is None)
    assert action(client, "shadow_off") == 202
    until(client, lambda s: s["shadow"]["state"] == "off")
    assert pair.steps == ["open", "prepare", "finish", "close"]


def test_home_within_shadow_reuses_worker_and_locks_until_shadow_stops(
    rig, monkeypatch
):
    client, pair, _, _ = rig
    check = Mock()
    monkeypatch.setattr(control, "check_old_controllers", check)
    home = client.get(URL + "home").json()
    args = dict(revision=home["revision"])
    target = (CAMDOWN.home_deg, CAMDOWN.via_deg)
    assert action(client, "return_home", **args, resume_shadow=True) == 409
    assert action(client, "shadow_on", resume_shadow=True) == 409
    shadow(client)
    worker = client.app_state["runtime"].motion_manager._worker
    assert action(client, "shadow_on") == 409
    assert (
        client.post(
            URL + "home",
            json={
                **args,
                "confirmed": True,
                "home_deg": target[0],
                "via_deg": target[1],
            },
        ).status_code
        == 409
    )
    response = client.post(
        URL + "actions/return_home", json={**args, "session": None, "confirmed": True}
    )
    assert response.status_code == 409
    assert "影子模式与回位确认不符" in response.json()["detail"]
    assert client.get(URL + "state").json()["shadow"]["state"] == "on"
    assert pair.steps == ["open", "prepare"]
    assert action(client, "return_home", **args, resume_shadow=1) == 422
    assert (
        action(client, "return_home", **args, resume_shadow=True, confirmed=False)
        == 409
    )
    assert action(client, "return_home", revision="f" * 64, resume_shadow=True) == 409
    for _ in range(2):
        assert action(client, "return_home", **args, resume_shadow=True) == 202
        state = until(
            client, lambda s: s["state"] == "idle" and s["shadow"]["state"] == "on"
        )
        assert all(v["owned"] for v in state["control"].values())
        assert client.app_state["runtime"].motion_manager._worker is worker
    expected = ["open", "prepare"] + ["pause", target, "resume"] * 2
    assert pair.steps == expected
    assert action(client, "shadow_off") == 202
    until(client, lambda s: s["shadow"]["state"] == "off")
    assert pair.steps == [*expected, "finish", "close"]
    check.assert_called_once()
    assert action(client, "return_home", **args) == 202
    until(client, lambda s: s["state"] == "idle")
    assert pair.steps[-3:] == ["open", target, "close"]
    assert check.call_count == 2


def test_shadow_home_blocks_actions_through_reacquisition(rig, monkeypatch):
    client, pair, _, _ = rig
    _live_grip(monkeypatch, "following")
    shadow(client)
    until(client, lambda s: s["shadow"]["follower_grip"])
    args = dict(
        revision=client.get(URL + "home").json()["revision"], resume_shadow=True
    )
    entered, done = Event(), Event()

    def homing(*a, **kw):
        pair.ready = False
        entered.set()
        assert done.wait(3)

    monkeypatch.setattr(pair, "home", homing)
    try:
        assert action(client, "return_home", **args) == 202
        assert entered.wait(2)
        state = client.get(URL + "state").json()
        assert state["state"] == "homing" and state["shadow"]["state"] == "on"
        assert state["shadow"]["busy"] and "暂停跟随" in state["shadow"]["msg"]
        assert state["shadow"]["follower_grip"] is None
        assert all(v["owned"] for v in state["control"].values())
        assert action(client, "return_home", **args) == 409
        for name in ("shadow_off", "shadow_on", "start", "preview_off"):
            assert action(client, name) == 409
        assert client.post(_MODE_URL, json=_SWITCH).status_code == 409
    finally:
        done.set()
    state = until(client, lambda s: s["shadow"]["state"] == "starting")
    assert state["shadow"]["busy"]
    assert state["shadow"]["follower_grip"] is None
    assert action(client, "return_home", **args) == 409
    assert action(client, "start") == 409
    pair.ready = True
    until(client, lambda s: s["shadow"]["state"] == "on")


def test_shadow_home_failure_closes_without_resuming(rig, monkeypatch):
    client, pair, _, _ = rig
    shadow(client)
    args = dict(
        revision=client.get(URL + "home").json()["revision"], resume_shadow=True
    )
    monkeypatch.setattr(pair, "home", Mock(side_effect=RuntimeError("左夹爪卸力失败")))
    assert action(client, "return_home", **args) == 202
    state = until(client, lambda s: s["state"] == "error")
    assert state["shadow"]["state"] == "off" and "卸力失败" in state["error"]
    assert all(v["held"] is False for v in state["control"].values())
    assert pair.steps == ["open", "prepare", "close"]


@pytest.mark.parametrize("fault", ["moving", "missing_speed", "lock"])
def test_shadow_home_rechecks_both_arms_before_handoff(rig, monkeypatch, fault):
    client, pair, _, _ = rig
    shadow(client)
    args = dict(
        revision=client.get(URL + "home").json()["revision"], resume_shadow=True
    )
    if fault == "lock":
        monkeypatch.setattr(resources, "observe_control_lock", lambda c: (True, 0))
    else:

        def feedback(channel, profile):
            s = _feedback(channel, profile)
            speed = 0.03 if fault == "moving" else None
            return replace(
                s, joints=(replace(s.joints[0], velocity_rad_s=speed), *s.joints[1:])
            )

        monkeypatch.setattr(joints, "read_feedback", feedback)
    assert action(client, "return_home", **args) == 409
    assert pair.steps == ["open", "prepare"]


@pytest.mark.parametrize("phase", ["starting", "stopping"])
def test_home_cannot_queue_during_shadow_transition(rig, monkeypatch, phase):
    client, pair, _, _ = rig
    revision = client.get(URL + "home").json()["revision"]
    method = "prepare_shadow" if phase == "starting" else "finish_shadow"
    original = getattr(pair, method)
    entered, resume = Event(), Event()

    def pause():
        entered.set()
        assert resume.wait(3)
        original()

    monkeypatch.setattr(pair, method, pause)
    if phase == "stopping":
        shadow(client)
    try:
        assert (
            action(client, "shadow_on" if phase == "starting" else "shadow_off") == 202
        )
        assert entered.wait(2)
        assert client.get(URL + "state").json()["shadow"]["state"] == phase
        assert (
            action(client, "return_home", revision=revision, resume_shadow=True) == 409
        )
        assert action(client, "return_home", revision=revision) == 409
    finally:
        resume.set()
    if phase == "starting":
        until(client, lambda s: s["shadow"]["state"] == "on")
        assert action(client, "shadow_off") == 202
    until(client, lambda s: s["shadow"]["state"] == "off")
    assert pair.steps == ["open", "prepare", "finish", "close"]


def test_complete_recording(rig, monkeypatch):
    client, pair, preview, folder = rig
    check = Mock()
    monkeypatch.setattr(control, "check_old_controllers", check)
    shadow(client)
    assert action(client, "start") == 503
    assert action(client, "preview_on") == 202
    assert client.get(URL + "cameras/depth").content == b"depth"
    assert action(client, "start", False) == 202
    state = until(client, lambda s: s["ep"] >= 3)
    assert state["product"] is None
    sid = state["session"]
    revision = client.get(URL + "home").json()["revision"]
    assert action(client, "return_home", session=sid, revision=revision) == 409
    assert (
        action(
            client, "return_home", session=sid, revision=revision, resume_shadow=True
        )
        == 409
    )
    for cmd in ["preview_off", "shadow_off", "start"]:
        assert action(client, cmd, session=sid) == 409
    assert action(client, "stop", session="other") == 409
    assert action(client, "stop", False, session=sid) == 409
    assert action(client, "stop", session=sid) == 202
    state = until(client, lambda s: s["session"] is None)
    assert state["shadow"]["state"] == "on" and preview.on
    root = folder / sid
    manifest = json.loads((root / "manifest.json").read_text())
    assert manifest["status"] == "complete"
    assert "product" not in manifest
    rows = [json.loads(r) for r in (root / "samples.jsonl").read_text().splitlines()]
    assert len(rows) == manifest["samples"] == state["ep_saved"]
    row = rows[-1]
    assert row["joints"] == pair.snapshot() and row["gripper"] == pair.gripper_snapshot
    for sample in rows:
        assert sample["arm_timestamps"] == {
            "left": {"status_time": 10.5, "angle_times": [10.1, 10.2, 10.3, 10.4]},
            "right": {"status_time": 20.5, "angle_times": [20.1, 20.2, 20.3, 20.4]},
        }
    depth = row["images"]["depth"]
    assert depth["device_ns"] == 123 and (root / depth["path"]).read_bytes() == b"c"
    assert action(client, "preview_off") == 202
    check.assert_called_once()


def test_product_belongs_to_one_recording_through_save(rig, monkeypatch):
    client, _, _, folder = rig
    product = {"id": "P001", "name": "午餐肉"}
    other = {"id": "P002", "name": "牛肉粥"}
    saving, resume = Event(), Event()
    manifest = Recording._manifest

    def pause_save(record, status):
        if status == "complete":
            saving.set()
            assert resume.wait(3)
        manifest(record, status)

    monkeypatch.setattr(Recording, "_manifest", pause_save)
    shadow(client)
    assert action(client, "preview_on") == 202
    assert action(client, "start", product=product) == 202
    state = until(client, lambda s: s["ep"] >= 1)
    sid = state["session"]
    path = folder / sid / "manifest.json"
    assert state["product"] == json.loads(path.read_text())["product"] == product
    assert action(client, "stop", session=sid, product=other) == 409
    try:
        assert action(client, "stop", session=sid) == 202
        assert saving.wait(2)
        state = client.get(URL + "state").json()
        assert state["state"] == "stopping" and state["product"] == product
    finally:
        resume.set()
    assert until(client, lambda s: s["session"] is None)["product"] is None
    assert json.loads(path.read_text())["product"] == product

    assert action(client, "start") == 202
    next_state = until(client, lambda s: s["ep"] >= 1)
    assert next_state["product"] is None
    assert action(client, "stop", session=next_state["session"]) == 202
    until(client, lambda s: s["session"] is None)


def test_product_validation_precedes_recording(rig):
    client, _, preview, folder = rig
    product = {"id": "P003", "name": "汤米线"}
    assert action(client, "preview_on", product=product) == 409
    for bad in (
        None,
        "午餐肉",
        {"id": "P001"},
        dict(product, extra=True),
        dict(product, id=3),
        dict(product, id="P/003"),
        dict(product, id="a" * 65),
        dict(product, name=""),
        dict(product, name=" 汤米线"),
        dict(product, name="汤\n米线"),
        dict(product, name="汤" * 81),
    ):
        assert action(client, "start", product=bad) == 422
    assert not preview.on and not folder.exists()


@pytest.mark.parametrize("fault", ["control", "frames"])
def test_incomplete_recording(rig, fault):
    client, pair, preview, folder = rig
    shadow(client)
    assert action(client, "preview_on") == 202
    product = {"id": "P004", "name": "面巾纸"}
    assert action(client, "start", product=product) == 202
    sid = until(client, lambda s: s["ep"] >= 1)["session"]
    if fault == "control":
        pair.fail.set()
    else:
        preview.stale = True
    state = until(client, lambda s: s["session"] is None)
    if fault == "control":
        assert pair.steps == ["open", "prepare", "close"]
        assert state["shadow"]["state"] == "off"
    assert state["error"] and not state["ep_saved"]
    manifest = json.loads((folder / sid / "manifest.json").read_text())
    assert manifest["status"] == "incomplete" and manifest["product"] == product


def test_static_gravity_at_camdown():
    pytest.importorskip("numpy")
    model = Gravity()
    # 独立的 MuJoCo 静力计算，包含本机夹爪及 300 g TCP 负载。
    assert model.torque(tuple(map(math.radians, CAMDOWN.home_deg))) == pytest.approx(
        [
            0.03029743,
            -8.21118917,
            0.01534681,
            -2.25670567,
            0.00560438,
            0.00307886,
            -0.21921087,
        ],
        abs=1e-6,
    )
    with pytest.raises(ValueError):
        model.torque((float("nan"),) * 7)


# 人工模式请求使用同一套模拟设备和 HTTP 服务。普通采集动作不允许代替人工切换。
_MODE_URL = "/api/arms/left/mode"
_SWITCH = {
    "expected_control_mode": "CAN_CTRL",
    "expected_mode_feedback": "MOVE_MIT",
    "control_mode": "ETHERNET_CONTROL_MODE",
    "mode_feedback": "MOVE_J",
    "speed_percent": 30,
    "confirmed": True,
}


@pytest.fixture
def mode_rig(rig, monkeypatch):
    from vla_datacenter.runtime.arm import mode as arm_mode

    sent = []

    def send(config, *, verify, **params):
        verify()
        sent.append((config.channel, params))

    monkeypatch.setattr(arm_mode, "send_mode", send)
    return rig[0], rig[1], sent


def test_manual_mode_confirmation_lock_and_release(mode_rig, monkeypatch):
    client, pair, sent = mode_rig
    assert client.get(_MODE_URL).status_code == 405
    assert client.post(_MODE_URL + "?x=1", json=_SWITCH).status_code == 400
    assert (
        client.post(
            _MODE_URL, json=_SWITCH, headers={"Origin": "https://other.example"}
        ).status_code
        == 403
    )
    assert client.post("/api/arms/can0/mode", json=_SWITCH).status_code == 422
    for invalid in (
        {"confirmed": False},
        {"confirmed": 1},
        {"speed_percent": 0},
        {"speed_percent": 101},
        {"speed_percent": False},
        {"speed_percent": 1.1},
        {"extra": "test"},
        {"control_mode": "WEB_MODE"},
        {"mode_feedback": "MOVE_P"},
    ):
        assert client.post(_MODE_URL, json={**_SWITCH, **invalid}).status_code == 422
    with control_lock(CHANNELS["left"]):
        assert client.post(_MODE_URL, json=_SWITCH).status_code == 409
    for change in (
        {"expected_control_mode": "ETHERNET_CONTROL_MODE"},
        {"expected_mode_feedback": "MOVE_J"},
        {"control_mode": "CAN_CTRL", "mode_feedback": "MOVE_MIT"},
    ):
        assert client.post(_MODE_URL, json={**_SWITCH, **change}).status_code == 409
    assert sent == []
    check = Mock()
    monkeypatch.setattr(control, "check_old_controllers", check)
    response = client.post(_MODE_URL, json=_SWITCH)
    check.assert_called_once()
    assert response.status_code == 200
    assert response.headers["Cache-Control"] == "no-store"
    assert response.json() == {
        "control_mode": "ETHERNET_CONTROL_MODE",
        "mode_feedback": "MOVE_J",
    }
    assert sent == [(CHANNELS["left"], {**response.json(), "speed_percent": 30})]
    assert pair.steps == []
    assert client.get(URL + "state").json()["control"]["left"]["held"] is False


def test_mode_forbidden_during_shadow_and_recording(mode_rig):
    client, _, sent = mode_rig
    assert action(client, "preview_on") == 202
    shadow(client)
    assert client.post(_MODE_URL, json=_SWITCH).status_code == 409
    assert action(client, "start") == 202
    assert client.post(_MODE_URL, json=_SWITCH).status_code == 409
    assert sent == []


def test_mode_rechecks_before_send_and_rejects_concurrent_start(mode_rig, monkeypatch):
    from concurrent.futures import ThreadPoolExecutor

    from vla_datacenter.runtime.arm import mode as arm_mode

    client, pair, sent = mode_rig
    checking, release = Event(), Event()
    send = arm_mode.send_mode

    def wait_and_send(config, **kwargs):
        checking.set()
        assert release.wait(2)
        send(config, **kwargs)

    monkeypatch.setattr(arm_mode, "send_mode", wait_and_send)
    with ThreadPoolExecutor(1) as worker:
        outcome = worker.submit(client.post, _MODE_URL, json=_SWITCH)
        try:
            assert checking.wait(2)
            locks = client.get(URL + "state").json()["control"]
            assert locks["left"]["held"] is True and locks["right"]["held"] is False
            assert action(client, "shadow_on") == 409
            assert client.post("/api/arms/right/mode", json=_SWITCH).status_code == 409
            monkeypatch.setattr(
                joints,
                "read_feedback",
                lambda *args: replace(
                    _feedback(*args), control_mode="ETHERNET_CONTROL_MODE"
                ),
            )
        finally:
            release.set()
        assert outcome.result().status_code == 409
    assert pair.steps == sent == []
    assert client.get(URL + "state").json()["control"]["left"]["held"] is False


@pytest.mark.parametrize(
    "condition",
    [
        "fault",
        "teach",
        "old",
        "moving",
        "drift",
        "missing_speed",
        "moving_j",
        "offline",
    ],
)
def test_mode_requires_fresh_stationary_feedback(mode_rig, monkeypatch, condition):
    client, _, sent = mode_rig
    count = 0

    def feedback(*args):
        nonlocal count
        count += 1
        data = _feedback(*args)
        if condition == "offline":
            raise FeedbackUnavailable("offline")
        if condition == "fault":
            return replace(data, error_code=2)
        if condition == "teach":
            return replace(data, teach_status="ACTIVE")
        if condition == "old":
            return replace(data, timestamp=time.time() - 0.3)
        if condition == "moving_j":
            data = replace(data, mode_feedback="MOVE_J")
        joint = replace(
            data.joints[0],
            velocity_rad_s={
                "moving": 0.04,
                "moving_j": 0.04,
                "missing_speed": None,
            }.get(condition, 0),
            position_rad=0.02 if count > 1 else 0,
        )
        return replace(data, joints=(joint, *data.joints[1:]))

    monkeypatch.setattr(joints, "read_feedback", feedback)
    cmd = dict(_SWITCH)
    if condition == "moving_j":
        cmd["expected_mode_feedback"] = "MOVE_J"
    assert client.post(_MODE_URL, json=cmd).status_code == (
        503 if condition == "offline" else 409
    )
    assert sent == []


_INITIALIZE = "/api/arms/right/initialize"
_ENABLE_HOLD = {"confirmed": True, "enable_hold_confirmed": True}


@pytest.fixture
def initialization_rig(mode_rig, monkeypatch):
    import sys

    from vla_datacenter.runtime.arm import endpoint as arm
    from vla_datacenter.runtime.arm import initialization

    client, pair, modes = mode_rig
    # 旧版请求仅用于检验拒绝路径，禁止任何真实 CAN 访问。
    monkeypatch.setitem(sys.modules, "can", None)

    device = Mock(spec_set=["open", "close"])
    factory = Mock(return_value=device)
    factory.initialize.return_value = pair.feedback_snapshot()["right"]
    monkeypatch.setattr(initialization, "initialize", factory.initialize)
    monkeypatch.setattr(arm, "create_arm", factory)
    return client, pair, modes, factory


@pytest.mark.parametrize(
    "side,mode", [("left", "MOVE_J"), ("left", "MOVE_MIT"), ("right", "MOVE_MIT")]
)
def test_initialize_opens_only_selected_arm_under_lock(initialization_rig, side, mode):
    from unittest.mock import ANY, call

    client, pair, modes, factory = initialization_rig
    device = factory.return_value
    config = get_arms()[side]

    def verify_lock(*_, **kwargs):
        lease = device.open.call_args.kwargs["lease"]
        assert lease.channel == config.channel
        lease.verify()
        return replace(pair.feedback_snapshot()[side], mode_feedback=mode)

    factory.initialize.side_effect = verify_lock
    device.close.side_effect = verify_lock
    response = client.post(f"/api/arms/{side}/initialize", json=_ENABLE_HOLD)
    assert response.status_code == 200
    assert response.headers["Cache-Control"] == "no-store"
    assert response.json() == {
        "side": side,
        "initialized": True,
        "control_mode": "CAN_CTRL",
        "mode_feedback": mode,
    }
    factory.assert_called_once_with(config.channel, firmware=config.sdk_profile)
    factory.initialize.assert_called_once_with(
        device, config.firmware_version, side=side
    )
    assert device.method_calls == [
        call.open(lease=ANY, manual_mode=False),
        call.close(),
    ]
    assert modes == pair.steps == []
    assert client.get(URL + "state").json()["control"][side]["held"] is False


def test_initialize_requires_explicit_enable_hold_confirmation(initialization_rig):
    client, _, modes, factory = initialization_rig
    assert client.get(_INITIALIZE).status_code == 405
    assert client.post(_INITIALIZE + "?force=1", json=_ENABLE_HOLD).status_code == 400
    cross_origin = {"Origin": "https://other.example"}
    assert (
        client.post(_INITIALIZE, json=_ENABLE_HOLD, headers=cross_origin).status_code
        == 403
    )
    assert (
        client.post("/api/arms/can0/initialize", json=_ENABLE_HOLD).status_code == 422
    )
    for body in (
        {"confirmed": True, "power_off_confirmed": True},  # 旧版复位确认不能授权上电。
        {"confirmed": True},
        {"enable_hold_confirmed": True},
        {**_ENABLE_HOLD, "confirmed": False},
        {**_ENABLE_HOLD, "confirmed": 1},
        {**_ENABLE_HOLD, "enable_hold_confirmed": False},
        {**_ENABLE_HOLD, "enable_hold_confirmed": 1},
        {**_ENABLE_HOLD, "speed_percent": 37},
        {**_ENABLE_HOLD, "power_off_confirmed": True},
    ):
        assert client.post(_INITIALIZE, json=body).status_code == 422
    factory.assert_not_called()
    assert modes == []


def test_initialize_rejects_conflicts_before_open(initialization_rig, monkeypatch):
    client, _, _, factory = initialization_rig
    with control_lock(CHANNELS["right"]):
        assert client.post(_INITIALIZE, json=_ENABLE_HOLD).status_code == 409
    check = Mock(side_effect=control.ArmBusy("旧控制程序正在运行"))
    monkeypatch.setattr(control, "check_old_controllers", check)
    assert client.post(_INITIALIZE, json=_ENABLE_HOLD).status_code == 409
    check.assert_called_once()
    factory.assert_not_called()
    assert client.get(URL + "state").json()["control"]["right"]["held"] is False


def test_stationary_unreached_move_j_allows_manual_switch_and_initialization(
    initialization_rig, monkeypatch
):
    client, _, modes, factory = initialization_rig
    monkeypatch.setattr(
        joints,
        "read_feedback",
        lambda *a: replace(
            _feedback(*a), control_mode="ETHERNET_CONTROL_MODE", mode_feedback="MOVE_J"
        ),
    )
    command = {
        **_SWITCH,
        "expected_control_mode": "ETHERNET_CONTROL_MODE",
        "expected_mode_feedback": "MOVE_J",
        "control_mode": "CAN_CTRL",
        "mode_feedback": "MOVE_MIT",
    }
    assert client.post("/api/arms/right/mode", json=command).status_code == 200
    assert client.post(_INITIALIZE, json=_ENABLE_HOLD).status_code == 200
    factory.initialize.assert_called_once_with(
        factory.return_value, get_arms()["right"].firmware_version, side="right"
    )
    assert modes == [
        (
            CHANNELS["right"],
            dict(control_mode="CAN_CTRL", mode_feedback="MOVE_MIT", speed_percent=30),
        )
    ]


@pytest.mark.parametrize(
    "failure, status", [("open", 503), ("io", 503), ("rejected", 409)]
)
def test_initialize_failure_releases_lock_without_retry(
    initialization_rig, failure, status
):
    from vla_datacenter.drivers.arm.base import ArmNotReady

    client, pair, modes, factory = initialization_rig
    device = factory.return_value
    if failure == "open":
        device.open.side_effect = OSError("open failed")
    elif failure == "io":
        factory.initialize.side_effect = OSError("TX failed")
    else:
        factory.initialize.side_effect = ArmNotReady("未确认 MOVE_MIT")
    response = client.post(_INITIALIZE, json=_ENABLE_HOLD)
    assert response.status_code == status
    assert factory.initialize.call_count == (0 if failure == "open" else 1)
    factory.assert_called_once()
    device.open.assert_called_once()
    device.close.assert_called_once()
    assert modes == pair.steps == []
    assert client.get(URL + "state").json()["control"]["right"]["held"] is False


def test_initialize_rejects_lost_lease_before_reporting_success(
    initialization_rig, tmp_path
):
    client, _, _, factory = initialization_rig
    device = factory.return_value
    lock_path = tmp_path / "locks" / f"{CHANNELS['right']}.lock"
    factory.initialize.side_effect = lambda _arm, _version, *, side: lock_path.unlink()
    assert client.post(_INITIALIZE, json=_ENABLE_HOLD).status_code == 409
    factory.initialize.assert_called_once()
    device.close.assert_called_once()


def test_initialize_excludes_motion_and_mode_changes(initialization_rig):
    from concurrent.futures import ThreadPoolExecutor

    client, pair, modes, factory = initialization_rig
    checking, release = Event(), Event()

    def wait_for_feedback(arm, version, *, side):
        checking.set()
        assert release.wait(2)
        return pair.feedback_snapshot()[side]

    factory.initialize.side_effect = wait_for_feedback
    with ThreadPoolExecutor(1) as worker:
        outcome = worker.submit(client.post, _INITIALIZE, json=_ENABLE_HOLD)
        try:
            assert checking.wait(2)
            locks = client.get(URL + "state").json()["control"]
            assert locks["right"]["held"] is True and locks["left"]["held"] is False
            assert action(client, "shadow_on") == 409
            assert client.post(_MODE_URL, json=_SWITCH).status_code == 409
            assert (
                client.post("/api/arms/left/initialize", json=_ENABLE_HOLD).status_code
                == 409
            )
        finally:
            release.set()
        assert outcome.result().status_code == 200
    assert modes == pair.steps == []
    assert action(client, "preview_on") == 202
    shadow(client)
    assert client.post(_INITIALIZE, json=_ENABLE_HOLD).status_code == 409
    assert action(client, "start") == 202
    assert client.post(_INITIALIZE, json=_ENABLE_HOLD).status_code == 409
    factory.assert_called_once()


def test_new_motion_fault_takes_precedence_over_earlier_recording_error(rig):
    client, pair, preview, _ = rig
    shadow(client)
    assert action(client, "preview_on") == 202
    assert action(client, "start") == 202
    until(client, lambda s: s["ep"] >= 1)
    preview.stale = True
    state = until(client, lambda s: s["state"] == "error")
    assert state["shadow"]["state"] == "on" and "相机画面" in state["error"]
    pair.fail.set()
    state = until(client, lambda s: s["shadow"]["state"] == "off")
    assert state["error"] == "控制锁已丢失"


def test_runtime_shutdown_drains_recording_and_releases_devices(rig):
    client, pair, preview, folder = rig
    runtime = client.app_state["runtime"]
    shadow(client)
    assert action(client, "preview_on") == 202
    assert action(client, "start") == 202
    sid = until(client, lambda s: s["ep"] >= 1)["session"]
    runtime.close()
    assert pair.steps == ["open", "prepare", "finish", "close"]
    assert not preview.on and runtime.resource_manager.closed
    assert not runtime.collection_manager.status()["session"]
    assert not any(
        item["held"] for item in runtime.resource_manager.controls().values()
    )
    manifest = json.loads((folder / sid / "manifest.json").read_text())
    assert manifest["status"] == "incomplete" and "服务退出" in manifest["error"]
    assert action(client, "shadow_on") == 409


def test_shutdown_during_open_does_not_prepare_shadow(rig, monkeypatch):
    from concurrent.futures import ThreadPoolExecutor

    client, pair, _, _ = rig
    runtime = client.app_state["runtime"]
    opening, release, stopping = Event(), Event(), Event()

    def open_slowly():
        pair.steps.append("open")
        opening.set()
        assert release.wait(3)

    request_stop = runtime.motion_manager.request_stop

    def signal_stop():
        request_stop()
        stopping.set()

    monkeypatch.setattr(pair, "open", open_slowly)
    monkeypatch.setattr(runtime.motion_manager, "request_stop", signal_stop)
    with ThreadPoolExecutor(1) as worker:
        try:
            assert action(client, "shadow_on") == 202
            assert opening.wait(2)
            timeout = worker.submit(runtime.close)
            assert stopping.wait(2)
        finally:
            release.set()
        timeout.result(3)
    assert pair.steps == ["open", "close"]
    assert all(
        not item["held"] for item in runtime.resource_manager.controls().values()
    )


def test_motion_failure_rejects_new_actions_before_driver_close(rig, monkeypatch):
    client, pair, _, folder = rig
    closing, release = Event(), Event()
    close = pair.close

    def delay_close():
        closing.set()
        try:
            assert release.wait(3)
        finally:
            close()

    monkeypatch.setattr(pair, "close", delay_close)
    revision = client.get(URL + "home").json()["revision"]
    assert action(client, "preview_on") == 202
    shadow(client)
    try:
        pair.fail.set()
        assert closing.wait(2)
        state = client.get(URL + "state").json()
        assert state["shadow"]["state"] == "stopping"
        assert all(item["owned"] for item in state["control"].values())
        assert (
            action(client, "return_home", revision=revision, resume_shadow=True) == 409
        )
        assert action(client, "start") == 409
        assert client.post(_INITIALIZE, json=_ENABLE_HOLD).status_code == 409
        assert not folder.exists()
    finally:
        release.set()
    until(client, lambda s: s["shadow"]["state"] == "off")
    assert pair.steps == ["open", "prepare", "close"]


def test_failed_writer_launch_releases_session(rig, monkeypatch):
    client, _, _, _ = rig
    shadow(client)
    assert action(client, "preview_on") == 202
    with monkeypatch.context() as patch:
        patch.setattr(Recording, "start", Mock(side_effect=OSError("disk unavailable")))
        assert action(client, "start") == 503
    assert client.get(URL + "state").json()["session"] is None
    assert action(client, "start") == 202
    sid = until(client, lambda s: s["ep"] >= 1)["session"]
    assert action(client, "stop", session=sid) == 202
    until(client, lambda s: s["session"] is None)
