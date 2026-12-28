"""夹爪管理只读取配置和已发布的快照。"""

from unittest.mock import Mock

import pytest

from vla_datacenter.runtime.gripper import GripperManager
from vla_datacenter.runtime.gripper import manager as gripper_manager
from vla_datacenter.runtime.resources import Conflict


@pytest.fixture
def manager(monkeypatch):
    monkeypatch.delenv("VLA_GRIPPER_CONFIG", raising=False)
    return GripperManager()


def test_optional_configuration_and_invalid_file(manager, monkeypatch, tmp_path):
    manager.require_configured()
    state = manager.status(shadow="off", homing=False, closed=False)
    assert state["gripper_mode"] == "off"
    assert state["follower_grip"] is None
    monkeypatch.setenv("VLA_GRIPPER_CONFIG", str(tmp_path / "missing.json"))
    with pytest.raises(Conflict, match="夹爪配置无效，请检查设备标定和文件权限"):
        manager.require_configured()
    state = manager.status(shadow="off", homing=False, closed=False)
    assert state["gripper_mode"] == "invalid"


@pytest.fixture
def sample(monkeypatch):
    clock = Mock()
    clock.time.return_value = 10.0
    monkeypatch.setattr(gripper_manager, "time", clock)
    return {
        "follower_timestamp": 10.0,
        "follower_mm": 76.2,
        "follower_load": 36,
        "follower_torque_limit": 200,
        "follower_phase": "opening",
    }


def test_publish_copies_sample_and_reading_does_not_extend_lifetime(manager, sample):
    def read():
        return manager.status(shadow="starting", homing=False, closed=False)[
            "follower_grip"
        ]

    manager.publish(sample)
    sample["follower_mm"] = 20
    assert read() == dict(width_mm=76.2, load=36, torque_limit=200, phase="opening")
    gripper_manager.time.time.return_value = 10.09
    assert read()["width_mm"] == 76.2
    gripper_manager.time.time.return_value = 10.11
    assert read() is None
    sample["follower_timestamp"] = 10.11
    manager.publish(sample)
    assert read()["width_mm"] == 20
    manager.publish(None)
    assert read() is None


@pytest.mark.parametrize(
    ("shadow", "homing", "closed"),
    [
        ("off", False, False),
        ("starting", False, False),
        ("stopping", False, False),
        ("on", True, False),
        ("on", False, True),
    ],
)
def test_only_show_following_during_active_shadow(
    manager, sample, shadow, homing, closed
):
    sample["follower_phase"] = "following"
    manager.publish(sample)
    state = manager.status(shadow=shadow, homing=homing, closed=closed)
    assert state["follower_grip"] is None
    live = manager.status(shadow="on", homing=False, closed=False)
    assert live["follower_grip"]["phase"] == "following"
