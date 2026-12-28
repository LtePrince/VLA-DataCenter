"""标定 HTTP 生命周期、资源互斥和保存范围。所有动作使用临时站点与模拟夹爪。"""

import json
import time
from dataclasses import replace
from pathlib import Path
from threading import Event
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from fastapi.testclient import TestClient

from vla_datacenter.api.app import create_app
from vla_datacenter.drivers.gripper.base import ServoState
from vla_datacenter.drivers.gripper.st3215gripper import SpeedCalibration
from vla_datacenter.runtime import Runtime
from vla_datacenter.runtime.arm import feedback as joints
from vla_datacenter.runtime.gripper import calibration as gripper_calibration
from vla_datacenter.runtime.resources import Conflict

URL = "/api/gripper/calibration"
START = URL + "/start"
SPEED = URL + "/speed"
CONFIRM = {"confirmed": True}
SITE = Path(__file__).resolve().parents[2] / "configs" / "gripper_2080.json"


@pytest.fixture
def rig(tmp_path, monkeypatch):
    path = tmp_path / "site.json"
    path.write_bytes(SITE.read_bytes())
    path.chmod(0o600)
    monkeypatch.setenv("VLA_GRIPPER_CONFIG", str(path))
    monkeypatch.setenv("VLA_HOME_FILE", str(tmp_path / "home.json"))
    monkeypatch.setenv("STELLAR_LOCK_DIR", str(tmp_path / "locks"))
    device = Mock()
    device.state = ServoState(
        position=2748,
        goal=2758,
        enabled=False,
        torque=200,
        offset=7,
        low=300,
        high=3500,
        load=0,
        voltage=12,
        temperature=25,
        moving=False,
        model=2825,
        servo_id=1,
    )
    device.read.return_value = device.state
    release = Event()
    release.set()

    def measure(*, on_phase, cancelled):
        on_phase("closing")
        while not release.wait(0.005):
            if cancelled():
                raise InterruptedError("已停止")
        on_phase("opening")
        return 1940, 2748

    device.calibrate.side_effect = measure
    factory = Mock(return_value=device)
    monkeypatch.setattr(gripper_calibration, "create_follower", factory)
    monkeypatch.setattr(joints, "read_feedback", Mock(side_effect=AssertionError))
    runtime = Runtime()
    with TestClient(create_app(runtime_factory=lambda: runtime)) as client:
        yield SimpleNamespace(
            client=client,
            device=device,
            release=release,
            factory=factory,
            resources=runtime.resource_manager,
            path=path,
            runtime=runtime,
        )


def wait(client, phase):
    deadline = time.monotonic() + 2
    while time.monotonic() < deadline:
        data = client.get(URL).json()
        if data["state"] == phase:
            return data
        time.sleep(0.005)
    raise AssertionError(data)


def start(client):
    response = client.post(START, json=CONFIRM)
    assert response.status_code == 202
    assert response.headers["cache-control"] == "no-store"
    assert response.json()["state"] == "starting"
    return {"job_id": response.json()["job_id"]}


def test_query_and_invalid_commands_do_not_access_device(rig):
    client = rig.client
    status = client.get(URL)
    assert status.headers["cache-control"] == "no-store"
    assert status.json() == {
        "state": "idle",
        "kind": "position",
        "speed": 400,
        "target_close_s": 1.0,
        "speed_blocked_reason": None,
        "speed_result": None,
        "error": None,
        "blocked_reason": None,
        "job_id": None,
        "servo_id": 1,
        "result": None,
        "current": dict(
            closed_count=287,
            open_count=1339,
            grip_count=187,
            open_mm=178.0,
            target_open_mm=110,
            target_open_count=937,
            offset_raw=0,
        ),
    }
    assert client.get(URL + "?query=1").status_code == 400
    assert client.post(START, json={"confirmed": False}).status_code == 409
    for body in ({}, {"confirmed": 1}, {**CONFIRM, "port": "other"}):
        assert client.post(START, json=body).status_code == 422
    cross = {"Origin": "https://other.example"}
    assert client.post(START, json=CONFIRM, headers=cross).status_code == 403
    assert client.post(START, content="{}").status_code == 415
    assert client.post(URL + "/save", json={"job_id": "x"}).status_code == 422
    rig.factory.assert_not_called()


@pytest.mark.parametrize("case", ["disabled", "observe", "invalid"])
def test_unmanaged_or_missing_config_blocks_start(rig, case, monkeypatch):
    if case == "disabled":
        monkeypatch.delenv("VLA_GRIPPER_CONFIG")
    elif case == "observe":
        data = json.loads(rig.path.read_bytes())
        rig.path.write_text(
            json.dumps(dict(mode="observe", port=data["port"], servo_id=1))
        )
    else:
        rig.path.chmod(0o666)
    assert rig.client.get(URL).json()["blocked_reason"]
    assert rig.client.post(START, json=CONFIRM).status_code == 409
    rig.factory.assert_not_called()


def test_preview_discard_and_stale_job_cannot_overwrite(rig):
    client = rig.client
    original = rig.path.read_bytes()
    job = start(client)
    preview = wait(client, "ready")
    assert preview["current"]["offset_raw"] == 0
    assert preview["result"] == dict(
        closed_count=1940,
        open_count=2748,
        grip_count=1840,
        open_mm=178,
        offset_raw=7,
        target_open_mm=110,
        target_open_count=2439,
    )
    assert client.get(URL).json() == preview
    assert rig.path.read_bytes() == original
    rig.device.close.assert_called_once()
    assert client.post(START, json=CONFIRM).status_code == 409
    assert client.post(SPEED, json=CONFIRM).status_code == 409
    assert client.post(URL + "/save", json={**job, "open_count": 33}).status_code == 422
    assert client.post(URL + "/cancel", json=job).status_code == 409
    discarded = client.post(URL + "/discard", json=job).json()
    assert discarded["state"] == "idle" and discarded["result"] is None
    new = start(client)
    assert job != new
    wait(client, "ready")
    for action in ("save", "discard", "cancel"):
        assert client.post(URL + "/" + action, json=job).status_code == 409
    assert rig.path.read_bytes() == original
    saved = client.post(URL + "/save", json=new)
    assert saved.status_code == 200 and saved.json()["state"] == "saved"
    assert saved.json()["current"] == preview["result"]
    assert saved.json()["result"] is None
    assert client.post(URL + "/save", json=new).status_code == 409
    assert rig.factory.call_count == 2


def test_changed_file_blocks_save_and_allows_discard(rig):
    job = start(rig.client)
    wait(rig.client, "ready")
    data = json.loads(rig.path.read_bytes())
    data["speed"] = 180
    rig.path.write_text(json.dumps(data))
    assert "变更" in rig.client.get(URL).json()["blocked_reason"]
    assert rig.client.post(URL + "/save", json=job).status_code == 409
    assert json.loads(rig.path.read_bytes()) == data
    assert rig.client.post(URL + "/discard", json=job).status_code == 200


def test_save_error_keeps_preview_for_retry(rig, monkeypatch):
    job = start(rig.client)
    preview = wait(rig.client, "ready")
    with monkeypatch.context() as patch:
        patch.setattr(
            gripper_calibration,
            "save_gripper_calibration",
            Mock(side_effect=PermissionError),
        )
        assert rig.client.post(URL + "/save", json=job).status_code == 503
    assert rig.client.get(URL).json() == preview
    assert rig.client.post(URL + "/save", json=job).status_code == 200


@pytest.mark.parametrize(
    "change,reason",
    [
        (dict(model=99), "型号"),
        (dict(servo_id=77), "ID"),
        (dict(mode=1), "位置模式"),
        (dict(voltage=7), "电压"),
        (dict(fault=2), "故障"),
        (dict(pending=True), "待执行"),
    ],
)
def test_preflight_rejects_before_movement(rig, change, reason):
    rig.device.read.return_value = replace(rig.device.state, **change)
    start(rig.client)
    data = wait(rig.client, "failed")
    assert reason in data["error"] and data["result"] is None
    rig.device.calibrate.assert_not_called()
    rig.device.close.assert_called_once()
    assert rig.resources.calibrating is False


@pytest.mark.parametrize(
    "change,reason",
    [
        (dict(enabled=True), "失能"),
        (dict(low=1900), "夹持目标"),
        (dict(high=2700), "限位"),
        (dict(offset=12), "零点"),
    ],
)
def test_unusable_result_cannot_be_saved(rig, change, reason):
    rig.device.state = replace(rig.device.state, **change)
    job = start(rig.client)
    data = wait(rig.client, "failed")
    assert reason in data["error"] and data["result"] is None
    assert rig.client.post(URL + "/save", json=job).status_code == 409
    rig.device.close.assert_called_once()


def test_motion_ownership_blocks_start_and_save(rig):
    owner = Mock()
    rig.resources.claim_motion(owner)
    assert rig.client.get(URL).json()["blocked_reason"]
    assert rig.client.post(START, json=CONFIRM).status_code == 409
    rig.factory.assert_not_called()
    rig.resources.release_motion(owner)
    job = start(rig.client)
    wait(rig.client, "ready")
    rig.resources.claim_motion(owner)
    assert rig.client.post(URL + "/save", json=job).status_code == 409
    rig.resources.release_motion(owner)
    assert rig.client.post(URL + "/save", json=job).status_code == 200


def test_running_excludes_motion_and_can_cancel(rig):
    rig.release.clear()
    client = rig.client
    job = start(client)
    wait(client, "closing")
    assert client.post(START, json=CONFIRM).status_code == 409
    for action in ("save", "discard"):
        assert client.post(URL + "/" + action, json=job).status_code == 409
    for action, data in (("shadow_on", {}), ("return_home", {"revision": "a" * 64})):
        response = client.post(
            "/api/collection/actions/" + action,
            json={**CONFIRM, "session": None, **data},
        )
        assert response.status_code == 409
        assert "标定" in response.json()["detail"]
    with pytest.raises(Conflict, match="标定"), rig.resources.manual_arm():
        pass
    assert client.post(URL + "/cancel", json=job).status_code == 202
    assert wait(client, "cancelled")["result"] is None
    rig.device.close.assert_called_once()
    assert not rig.resources.calibrating
    rig.release.set()
    start(client)
    wait(client, "ready")


def test_shutdown_waits_for_driver_cleanup(rig):
    rig.release.clear()
    start(rig.client)
    wait(rig.client, "closing")
    rig.runtime.close()
    assert rig.runtime.gripper_manager.calibration.status()["state"] == "cancelled"
    rig.device.close.assert_called_once()
    assert not rig.resources.calibrating


def test_speed_requires_confirmation_and_existing_20_percent_limit(rig):
    client = rig.client
    assert client.post(SPEED, json={"confirmed": False}).status_code == 409
    for key in ("speed", "target_close_s", "acceleration"):
        assert client.post(SPEED, json={**CONFIRM, key: 5}).status_code == 422
    data = json.loads(rig.path.read_bytes())
    data["calibration"]["max_torque_pct"] = 10
    rig.path.write_text(json.dumps(data))
    assert "20%" in client.get(URL).json()["speed_blocked_reason"]
    assert client.post(SPEED, json=CONFIRM).status_code == 409
    rig.factory.assert_not_called()


def test_speed_requires_valid_mechanical_calibration(rig):
    assert rig.client.post(SPEED, json=CONFIRM).status_code == 202
    assert "零点" in wait(rig.client, "failed")["error"]
    rig.device.calibrate_speed.assert_not_called()
    rig.device.close.assert_called_once()


@pytest.fixture
def measuring_speed(rig):
    rig.device.state = replace(
        rig.device.state,
        position=287,
        goal=187,
        offset=0,
        low=0,
        goal_speed=400,
        acceleration=20,
    )
    rig.device.read.side_effect = lambda: rig.device.state
    rig.release.clear()

    def measure(distance_mm, *, target_close_s, on_phase, cancelled):
        assert (distance_mm, target_close_s) == (110, 1.0)
        on_phase("closing")
        while not rig.release.wait(0.005):
            if cancelled():
                raise InterruptedError("已停止")
        rig.device.state = replace(rig.device.state, goal_speed=440)
        return SpeedCalibration(110, 1.1, 100, 400, 440, 200)

    rig.device.calibrate_speed.side_effect = measure
    response = rig.client.post(SPEED, json=CONFIRM)
    assert response.status_code == 202 and response.json()["kind"] == "speed"
    rig.job = {"job_id": response.json()["job_id"]}
    wait(rig.client, "closing")
    return rig


def test_cancel_speed_excludes_other_jobs_and_preserves_file(measuring_speed):
    rig = measuring_speed
    original = rig.path.read_bytes()
    for action in (START, SPEED):
        assert rig.client.post(action, json=CONFIRM).status_code == 409
    cancel = URL + "/cancel"
    assert rig.client.post(cancel, json={"job_id": "0" * 32}).status_code == 409
    assert rig.client.post(cancel, json=rig.job).status_code == 202
    assert wait(rig.client, "cancelled")["speed_result"] is None
    assert rig.path.read_bytes() == original
    assert not rig.resources.calibrating
    rig.device.close.assert_called_once()


@pytest.mark.parametrize("failure", ["changed", "unwritable"])
def test_speed_save_failure_restores_old_ram_speed(
    measuring_speed, failure, monkeypatch
):
    rig = measuring_speed
    if failure == "changed":
        data = json.loads(rig.path.read_bytes())
        data["calibration"]["target_open_mm"] = 100
        rig.path.write_text(json.dumps(data))
    else:
        monkeypatch.setattr(
            gripper_calibration, "save_gripper_speed", Mock(side_effect=PermissionError)
        )
    original = rig.path.read_bytes()
    rig.release.set()
    status = wait(rig.client, "failed")
    assert status["speed_result"] is None and status["speed"] == 400
    assert rig.path.read_bytes() == original
    rig.device.set_speed.assert_called_once_with(400)
    rig.device.close.assert_called_once()
    assert not rig.resources.calibrating
