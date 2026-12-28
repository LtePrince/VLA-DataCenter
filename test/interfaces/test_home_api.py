"""用临时文件测试 HOME。未接触设备和真实配置。"""

import hashlib
import json
from unittest.mock import Mock

import pytest
from fastapi.testclient import TestClient

from vla_datacenter.api.app import create_app
from vla_datacenter.configs.home import CAMDOWN
from vla_datacenter.runtime import resources
from vla_datacenter.types.nero import WORK_LIMITS_DEG
from vla_datacenter.utils.storage import home as store

URL = "/api/collection/home"


@pytest.fixture
def panel(monkeypatch, tmp_path):
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.delenv("VLA_HOME_FILE", raising=False)
    monkeypatch.setenv("STELLAR_LOCK_DIR", str(tmp_path / "locks"))
    path = tmp_path / ".config/vla-datacenter/home.json"
    path.parent.mkdir(parents=True)
    path.write_text(
        json.dumps(
            {
                "home_version": "camdown_20261202",
                "home_deg": [-90, -63.85, 0, 110.23, 0, 0, 8.62],
                "via_deg": [-90, -72.08, 0, 109.45, 0, 0, 17.64],
                "speed": 0.6,
                "open_gripper_mm": 80,
                "note": "原始配置",
            }
        )
    )
    path.chmod(0o640)
    with TestClient(create_app()) as client:
        result = client.get(URL)
        assert result.status_code == 200
        assert result.headers["cache-control"] == "no-store"
        config = result.json()
        assert config["versions"] == [config["current"]]
        assert config["current"]["name"] == "camdown_20261202"
        body = {
            "revision": config["revision"],
            "home_deg": config["current"]["home_deg"],
            "via_deg": config["current"]["via_deg"],
            "confirmed": True,
        }
        body["home_deg"][0] = -89.5
        body["via_deg"][1] = -72.01
        yield client, path, body


def test_save_and_restore(panel):
    client, path, body = panel
    raw = path.read_bytes()
    result = client.post(URL, json=body)
    assert result.status_code == 200
    updated = result.json()
    assert updated["revision"] != body["revision"]
    assert updated == client.get(URL).json()
    assert updated["current"]["home_deg"] == body["home_deg"]
    assert updated["current"]["via_deg"] == body["via_deg"]
    saved = json.loads(path.read_bytes())
    assert path.stat().st_mode & 0o777 == 0o640
    assert saved["speed"] == 0.6 and saved["open_gripper_mm"] == 80
    assert saved["note"] == "原始配置"
    assert saved["home_version"].startswith("manual_")
    backups = list(path.parent.glob("*.bak_*"))
    assert len(backups) == 1 and backups[0].read_bytes() == raw
    versions = list((path.parent / "home_versions").glob("*.json"))
    assert len(versions) == 1
    version = json.loads(versions[0].read_bytes())
    assert version["name"] == saved["home_version"] == versions[0].stem
    canonical = {k: [float(v) for v in body[k]] for k in ("home_deg", "via_deg")}
    fingerprint = hashlib.sha256(
        json.dumps(canonical, sort_keys=True, separators=(",", ":")).encode()
    ).hexdigest()
    assert version["fingerprint"] == fingerprint
    # 重复旧请求时版本冲突。当前版本下同值提交不会再写入。
    assert client.post(URL, json=body).status_code == 409
    body["revision"] = updated["revision"]
    assert client.post(URL, json=body).json() == updated
    assert list(path.parent.glob("*.bak_*")) == backups
    preset = updated["versions"][0]
    body.update(home_deg=preset["home_deg"], via_deg=preset["via_deg"])
    assert client.post(URL, json=body).json()["current"] == preset
    assert json.loads(path.read_bytes()) == json.loads(raw)


@pytest.mark.parametrize(
    "patch",
    [
        {"confirmed": False},
        {"confirmed": 1},
        {"confirmed": "true"},
        {"revision": "bad"},
        {"cmd": "force_home"},
        {"path": "/tmp/home"},
        {"home_deg": [0] * 6},
        {"via_deg": [0] * 8},
        {"home_deg": [True] * 7},
        {"home_deg": ["1"] * 7},
        {"home_deg": [0.001] * 7},
        {"home_deg": [0, 0, 0, 124, 0, 0, 0]},
        {"via_deg": [0, 0, 0, 0, 0, -43, 0]},
    ],
)
def test_strict_update(panel, patch):
    client, path, body = panel
    raw = path.read_bytes()
    assert client.post(URL, json=body | patch).status_code == 422
    assert path.read_bytes() == raw


@pytest.mark.parametrize("field", ["home_deg", "via_deg"])
def test_limits(panel, field):
    client, _, body = panel
    for j, (lo, hi) in enumerate(WORK_LIMITS_DEG):
        for value in (lo - 0.01, hi + 0.01):
            values = [0] * 7
            values[j] = value
            assert client.post(URL, json=body | {field: values}).status_code == 422


@pytest.mark.parametrize("occupied", [True, None])
def test_locks(panel, monkeypatch, occupied):
    client, path, body = panel
    monkeypatch.setattr(resources, "observe_control_lock", lambda c: (occupied, None))
    assert client.post(URL, json=body).status_code == 409
    assert list(path.parent.iterdir()) == [path]


def test_origin_and_stale_revision(panel):
    client, path, body = panel
    assert (
        client.post(URL, json=body, headers={"Origin": "http://other"}).status_code
        == 403
    )
    assert client.post(URL + "?cmd=home", json=body).status_code == 400
    with store.edit_home():
        assert client.post(URL, json=body).status_code == 409
    path.write_bytes(path.read_bytes() + b" ")
    assert client.post(URL, json=body).status_code == 409


def test_file_changed_while_checking(panel, monkeypatch):
    client, path, body = panel
    changed = path.read_bytes() + b" "
    monkeypatch.setattr(
        client.app_state["runtime"].resource_manager,
        "require_free",
        lambda: path.write_bytes(changed),
    )
    assert client.post(URL, json=body).status_code == 409
    assert path.read_bytes() == changed


def test_replace_failure(panel, monkeypatch):
    client, path, body = panel
    raw = path.read_bytes()
    monkeypatch.setattr(store.os, "replace", Mock(side_effect=OSError))
    assert client.post(URL, json=body).status_code == 503
    assert path.read_bytes() == raw
    assert next(path.parent.glob("*.bak_*")).read_bytes() == raw


@pytest.mark.parametrize("raw", [b"bad", b"[]", b"{}", b'{"home_deg":[1]}'])
def test_unreadable_source(panel, raw):
    client, path, body = panel
    path.write_bytes(raw)
    assert client.get(URL).status_code == 503
    assert client.post(URL, json=body).status_code == 503
    assert path.read_bytes() == raw


@pytest.mark.parametrize("v", ["NaN", "Infinity", "1e999", "-Infinity"])
def test_nonfinite_rejected(panel, v):
    client, path, body = panel
    invalid = json.dumps(body).replace("-89.5", v)
    assert (
        client.post(
            URL, content=invalid, headers={"Content-Type": "application/json"}
        ).status_code
        == 422
    )
    assert list(path.parent.iterdir()) == [path]


def test_no_file_starts_with_builtin_and_never_uses_legacy(
    panel, monkeypatch, tmp_path
):
    client, path, body = panel
    legacy = tmp_path / ".config/stellar/home_right.json"
    legacy.parent.mkdir()
    legacy.write_bytes(b"ignored")
    path.unlink()
    path.parent.rmdir()
    config = client.get(URL).json()
    assert config["current"] == CAMDOWN.model_dump()
    assert not path.parent.exists()
    body["revision"] = config["revision"]
    assert client.post(URL, json=body).status_code == 200
    assert path.stat().st_mode & 0o777 == 0o600
    assert not list(path.parent.glob("*.bak_*"))
    assert legacy.read_bytes() == b"ignored"
    override = tmp_path / "other/home.json"
    monkeypatch.setenv("VLA_HOME_FILE", str(override))
    assert client.get(URL).json() == config
    assert not override.exists()
