"""用模拟夹爪验证真机测试入口，全程不访问串口。"""

import json
from dataclasses import replace
from pathlib import Path
from unittest.mock import call, create_autospec

import pytest

from vla_datacenter.drivers.gripper.base import ServoState

from . import probe_st3215_gripper as probe

_CONFIG = Path(__file__).resolve().parents[2] / "configs/gripper_2080.json"
_START = [call.open(), call.ping(), call.read()]


@pytest.fixture
def config_file(monkeypatch, tmp_path):
    config = tmp_path / "gripper.json"
    config.write_bytes(_CONFIG.read_bytes())
    config.chmod(0o600)
    monkeypatch.setenv("VLA_GRIPPER_CONFIG", str(config))
    return config


@pytest.fixture
def gripper(monkeypatch, config_file):
    factory = create_autospec(probe.ST3215Gripper)
    monkeypatch.setattr(probe, "ST3215Gripper", factory)
    device = factory.return_value
    device.state = ServoState(
        position=2200,
        goal=2200,
        feedback_goal=2200,
        enabled=False,
        torque=200,
        max_torque=1000,
        offset=0,
        low=0,
        high=4095,
        load=0,
        voltage=12.2,
        temperature=34,
        moving=False,
        model=2825,
        servo_id=1,
        opening=(2200 - 1921) / (2722 - 1921),
    )
    device.read.side_effect = lambda: device.state
    return device


@pytest.mark.parametrize("action", ["read", "enable", "disable", "move-closed"])
def test_preview_does_not_open_gripper(gripper, action):
    assert probe.main([action]) == 0
    assert not gripper.mock_calls


def test_read_only(gripper):
    assert probe.main(["read", "--execute"]) == 0
    assert gripper.mock_calls == [*_START, call.close()]


def test_probe_uses_configured_motion_parameters(gripper, config_file):
    settings = json.loads(config_file.read_text())
    settings.update(speed=150, acceleration=8)
    config_file.write_text(json.dumps(settings))
    assert probe.main(["move-closed", "--execute"]) == 0
    params = probe.ST3215Gripper.call_args.args[2]
    assert (params.speed, params.acceleration, params.torque_limit) == (150, 8, 200)


@pytest.mark.parametrize("action", ["read", "enable", "disable", "move-closed"])
def test_observe_without_calibration_only_reads(gripper, config_file, capsys, action):
    port = json.loads(config_file.read_text())["port"]
    config_file.write_text(json.dumps(dict(mode="observe", port=port, servo_id=1)))
    if action == "read":
        assert probe.main([action, "--execute"]) == 0
        assert gripper.mock_calls == [*_START, call.close()]
        assert "opening=None" in capsys.readouterr().out
    else:
        assert probe.main([action, "--execute"]) == 1
        probe.ST3215Gripper.assert_not_called()


@pytest.mark.parametrize(("error", "result"), [(None, 0), (TimeoutError, 1)])
def test_move_closed_once_and_close(gripper, error, result):
    gripper.grip.side_effect = error
    assert probe.main(["move-closed", "--execute"]) == result
    assert gripper.mock_calls == [call.open(), call.grip(), call.close()]


@pytest.mark.parametrize(
    ("action", "change"),
    [
        ("enable", {}),
        (
            "enable",
            {"position": 1852, "goal": 1931, "feedback_goal": 1852, "opening": 0.0},
        ),
        ("enable", {"feedback_goal": 1931}),
        ("disable", {"enabled": True, "goal": 1931}),
    ],
)
def test_switch_once_and_close(gripper, action, change):
    gripper.state = replace(gripper.state, **change)

    def switch():
        gripper.state = replace(gripper.state, enabled=action == "enable")

    getattr(gripper, action).side_effect = switch
    assert probe.main([action, "--execute"]) == 0
    assert gripper.mock_calls[:3] == _START
    assert [c for c in gripper.mock_calls[3:] if c != call.read()] == [
        getattr(call, action)(),
        call.close(),
    ]


@pytest.mark.parametrize(
    "change",
    [
        {"model": 0},
        {"servo_id": 2},
        {"mode": 3},
        {"pending": True},
        {"fault": 1},
        {"moving": True},
        {"speed": 1},
        {"load": 1},
        {"current": -5},
        {"torque": 0},
        {"torque": 400},
    ],
)
def test_invalid_feedback_blocks_enable(gripper, change):
    gripper.state = replace(gripper.state, **change)
    assert probe.main(["enable", "--execute"]) == 1
    assert gripper.mock_calls == [*_START, call.close()]


@pytest.mark.parametrize("action", ["enable", "disable"])
def test_write_timeout_is_not_retried(gripper, action):
    gripper.state = replace(gripper.state, enabled=action == "disable")
    getattr(gripper, action).side_effect = TimeoutError
    assert probe.main([action, "--execute"]) == 1
    assert gripper.mock_calls == [*_START, getattr(call, action)(), call.close()]
