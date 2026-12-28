"""参数刷新只由显式请求触发，各侧独立限频。"""

from unittest.mock import Mock

import pytest
from fastapi.testclient import TestClient

from vla_datacenter.api.app import create_app
from vla_datacenter.drivers.arm import ParameterUnavailable
from vla_datacenter.runtime.arm import parameters
from vla_datacenter.types.arm import FlangeLimits, JointLimits, MotorParameters
from vla_datacenter.utils.control_lock import control_lock

_PATH = "/api/arms/left/parameters"


@pytest.fixture
def api(monkeypatch, tmp_path):
    monkeypatch.setenv("STELLAR_LOCK_DIR", str(tmp_path))
    monkeypatch.setattr(parameters, "_next_query", {})
    clock = Mock(return_value=10.0)
    monkeypatch.setattr(parameters, "monotonic", clock)
    read = Mock(
        return_value=MotorParameters(
            timestamp=123.456,
            joints=[JointLimits(i, 110.0, -85.5, 2.3, None, 1) for i in range(1, 8)],
            flange=FlangeLimits(1.0, 0.6, 1.5, 4.0),
        )
    )
    monkeypatch.setattr(parameters, "read_parameters", read)
    with TestClient(create_app()) as client:
        yield client, read, clock


def test_manual_only(api):
    client, read, _ = api
    assert client.get("/health").status_code == 200
    assert client.get("/openapi.json").status_code == 200
    assert client.get(_PATH).status_code == 405
    assert client.post(_PATH.replace("left", "can0")).status_code == 422
    assert client.post(_PATH + "?cmd=write").status_code == 400
    assert client.post(_PATH, json={"channel": "can0"}).status_code == 400
    cross = {"Origin": "https://example.org"}
    assert client.post(_PATH, headers=cross).status_code == 403
    read.assert_not_called()


def test_manual_read_is_per_arm_and_independent_of_control_lock(api):
    client, read, clock = api
    with control_lock("can_nero_left"):
        response = client.post(_PATH)
    read.assert_called_once_with("can_nero_left", "v121")
    assert response.status_code == 200
    assert response.headers["cache-control"] == "no-store"
    data = response.json()
    assert (data["side"], data["channel"]) == ("left", "can_nero_left")
    assert data["timestamp"] == 123.456
    assert [j["index"] for j in data["joints"]] == list(range(1, 8))
    assert data["joints"][0]["max_acceleration_rad_s2"] is None
    assert data["flange"]["linear_acceleration_m_s2"] == 1.5

    retry = client.post(_PATH)
    assert retry.status_code == 429 and retry.headers["retry-after"] == "1"
    assert read.call_count == 1
    assert client.post("/api/arms/right/parameters").status_code == 200
    read.assert_called_with("can_nero_right", "v111")
    clock.return_value += 1.0
    assert client.post(_PATH).status_code == 200
    assert read.call_count == 3


def test_unavailable_does_not_retry_or_hold_reader(api):
    client, read, clock = api
    read.side_effect = ParameterUnavailable("未收到应答")
    failed = client.post(_PATH)
    assert failed.status_code == 503
    assert failed.json() == {"detail": "未收到应答"}
    assert failed.headers["cache-control"] == "no-store"
    read.assert_called_once()
    read.side_effect = None
    clock.return_value += 1.0
    assert client.post(_PATH).status_code == 200


def test_in_flight_does_not_queue(api):
    client, read, _ = api
    with parameters._readers["left"]:
        assert client.post(_PATH).status_code == 429
        read.assert_not_called()
        assert client.post("/api/arms/right/parameters").status_code == 200
