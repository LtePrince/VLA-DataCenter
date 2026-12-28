"""不连接 CAN，验证单臂配置、驱动生命周期和操作互斥。"""

from types import MappingProxyType
from unittest.mock import Mock, call

import pytest
from fastapi import FastAPI
from fastapi.testclient import TestClient

from vla_datacenter.api import arm_mode
from vla_datacenter.api import joints as joint_api
from vla_datacenter.api.dependencies import get_arm_manager
from vla_datacenter.configs import ArmConfig
from vla_datacenter.drivers.arm.feedback import FeedbackUnavailable
from vla_datacenter.drivers.arm.parameters import ParameterUnavailable
from vla_datacenter.runtime import resources
from vla_datacenter.runtime.arm import (
    ArmInitialization,
    ArmManager,
    ModeChange,
    endpoint,
    parameters,
)
from vla_datacenter.runtime.arm import feedback as joints
from vla_datacenter.runtime.resources import Conflict, ResourceManager


@pytest.fixture
def manager(monkeypatch, tmp_path):
    configs = MappingProxyType(
        {"left": ArmConfig("sim_a", "1.11"), "right": ArmConfig("sim_b", "1.23")}
    )
    monkeypatch.setenv("STELLAR_LOCK_DIR", str(tmp_path))
    monkeypatch.setattr(resources, "get_arms", lambda: configs)
    return ResourceManager()


def test_endpoints_create_independent_drivers_on_demand(manager, monkeypatch):
    factory = Mock(side_effect=[Mock(), Mock(), Mock()])
    monkeypatch.setattr(endpoint, "create_arm", factory)
    arms = ArmManager(manager)
    assert arms.configs is manager.configs
    assert arms.left.side == "left" and arms.left.config is manager.configs["left"]
    assert arms.right.side == "right" and arms.right.config is manager.configs["right"]
    factory.assert_not_called()

    drivers = [arms.create_driver(side) for side in ("left", "right", "left")]
    assert len(set(drivers)) == 3
    assert factory.call_args_list == [
        call("sim_a", firmware="v111"),
        call("sim_b", firmware="v121"),
        call("sim_a", firmware="v111"),
    ]
    for driver in drivers:
        driver.open.assert_not_called()


def test_feedback_and_parameters_use_resource_config(manager, monkeypatch):
    arms = ArmManager(manager)
    feedback = Mock(side_effect=FeedbackUnavailable("offline"))
    limits = Mock(side_effect=ParameterUnavailable("offline"))
    monkeypatch.setattr(joints, "read_feedback", feedback)
    monkeypatch.setattr(parameters, "read_parameters", limits)
    monkeypatch.setattr(parameters, "_next_query", {})
    with manager.manual_arm():
        with pytest.raises(Conflict, match="左臂反馈不可用"):
            arms.require_ready()
        with pytest.raises(ParameterUnavailable):
            arms.query_parameters("right")
    feedback.assert_called_once_with("sim_a", "v111")
    limits.assert_called_once_with("sim_b", "v121")


def test_manual_calls_share_motion_exclusion(manager, monkeypatch):
    arms = ArmManager(manager)
    check, hold = Mock(), Mock()
    monkeypatch.setattr(endpoint, "check_control", check)
    monkeypatch.setattr(endpoint, "hold_current", hold)
    task = Mock()
    manager.claim_motion(task)
    with pytest.raises(Conflict):
        arms.check_control("left")
    with pytest.raises(Conflict):
        arms.hold_current("right", 0.5)
    check.assert_not_called()
    hold.assert_not_called()

    manager.release_motion(task)
    assert arms.check_control("left") is check.return_value
    assert arms.hold_current("right", 0.5) is hold.return_value
    check.assert_called_once_with("sim_a", "v111")
    hold.assert_called_once_with("sim_b", "v121", 0.5)


def test_arm_routes_need_only_the_injected_arm_manager():
    app = FastAPI()
    app.include_router(arm_mode.router)
    app.include_router(joint_api.router)
    arms = Mock(spec=ArmManager)
    arms.initialize_arm.return_value.mode_feedback = "MOVE_MIT"
    arms.read_joints.side_effect = FeedbackUnavailable("offline")
    arms.query_parameters.side_effect = ParameterUnavailable("offline")
    app.dependency_overrides[get_arm_manager] = lambda: arms
    init = ArmInitialization(confirmed=True, enable_hold_confirmed=True)
    mode = ModeChange(
        expected_control_mode="CAN_CTRL",
        expected_mode_feedback="MOVE_MIT",
        control_mode="ETHERNET_CONTROL_MODE",
        mode_feedback="MOVE_J",
        speed_percent=30,
        confirmed=True,
    )
    with TestClient(app) as client:
        assert client.get("/api/arms/left/joints").status_code == 503
        assert client.post("/api/arms/right/parameters").status_code == 503
        response = client.post("/api/arms/right/initialize", json=init.model_dump())
        assert response.status_code == 200
        response = client.post("/api/arms/left/mode", json=mode.model_dump())
        assert response.status_code == 200
    assert arms.method_calls == [
        call.read_joints("left"),
        call.query_parameters("right"),
        call.initialize_arm("right", init),
        call.switch_mode("left", mode),
    ]
