"""HTTP 到持锁线程、相机快照和文件的离线集成测试。"""

import json
import math
import time
from contextlib import ExitStack
from threading import Event

import pytest
from fastapi.testclient import TestClient

from vla_datacenter.api.app import create_app
from vla_datacenter.configs import get_arms
from vla_datacenter.drivers.arm.control import control_lock
from vla_datacenter.drivers.arm.gravity import Gravity
from vla_datacenter.drivers.arm.home import CAMDOWN
from vla_datacenter.runtime import collection
from vla_datacenter.runtime.collection import CollectionRuntime
from vla_datacenter.types.frames import CameraFrame, StreamFrame

URL = "/api/collection/"
CHANNELS = {side: arm.channel for side, arm in get_arms().items()}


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

    def open(self):
        self.steps.append("open")
        for channel in CHANNELS.values():
            self.stack.enter_context(control_lock(channel))

    def prepare_shadow(self):
        self.steps.append("prepare")

    def step(self):
        if self.fail.is_set():
            raise RuntimeError("控制锁已丢失")

    def home(self, goal, via, stop):
        self.steps.append((goal, via))

    def finish_shadow(self):
        self.steps.append("finish")

    def close(self):
        self.stack.close()
        self.steps.append("close")

    def snapshot(self):
        return {"left": [0.1] * 7, "right": [0.2] * 7}


@pytest.fixture
def rig(tmp_path, monkeypatch):
    monkeypatch.setenv("VLA_DATA_DIR", str(tmp_path / "data"))
    monkeypatch.setenv("STELLAR_LOCK_DIR", str(tmp_path / "locks"))
    monkeypatch.setenv("VLA_HOME_FILE", str(tmp_path / "home.json"))
    monkeypatch.setattr(collection, "check_old_controllers", lambda: None)
    pair, preview = Pair(), Preview()
    app = create_app()
    app.state.collection = CollectionRuntime(preview, lambda: pair)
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
    assert all(v["owned"] for v in state["control"].values())


def test_no_side_effects_and_confirmation(rig):
    client, pair, preview, folder = rig
    assert client.get(URL + "state").json()["state"] == "idle"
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


def test_home_and_shadow_do_not_reopen(rig):
    client, pair, _, _ = rig
    home = client.get(URL + "home").json()
    args = dict(revision=home["revision"])
    assert action(client, "return_home", **args) == 202
    until(client, lambda s: s["state"] == "idle")
    target = (CAMDOWN.home_deg, CAMDOWN.via_deg)
    assert pair.steps == ["open", target, "close"]
    pair.steps.clear()
    shadow(client)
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
    assert action(client, "return_home", **args) == 202
    until(client, lambda s: s["state"] == "idle" and s["shadow"]["state"] == "on")
    assert action(client, "shadow_off") == 202
    until(client, lambda s: s["shadow"]["state"] == "off")
    assert pair.steps == ["open", "prepare", target, "prepare", "finish", "close"]


def test_complete_recording(rig):
    client, pair, preview, folder = rig
    shadow(client)
    assert action(client, "start") == 503
    assert action(client, "preview_on") == 202
    assert client.get(URL + "cameras/depth").content == b"depth"
    assert action(client, "start", False) == 202
    state = until(client, lambda s: s["ep"] >= 3)
    sid = state["session"]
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
    rows = [json.loads(r) for r in (root / "samples.jsonl").read_text().splitlines()]
    assert len(rows) == manifest["samples"] == state["ep_saved"]
    row = rows[-1]
    assert row["joints"] == pair.snapshot() and row["gripper"] == pair.gripper_snapshot
    depth = row["images"]["depth"]
    assert depth["device_ns"] == 123 and (root / depth["path"]).read_bytes() == b"c"
    assert action(client, "preview_off") == 202


@pytest.mark.parametrize("fault", ["control", "frames"])
def test_incomplete_recording(rig, fault):
    client, pair, preview, folder = rig
    shadow(client)
    assert action(client, "preview_on") == 202
    assert action(client, "start") == 202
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
    assert (
        json.loads((folder / sid / "manifest.json").read_text())["status"]
        == "incomplete"
    )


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
