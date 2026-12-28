"""离线验证主爪触发阈值、左爪运动参数与观察模式。"""

import json
from pathlib import Path

import pytest
from pydantic import ValidationError

from vla_datacenter.configs.gripper import GripperConfig, gripper_status
from vla_datacenter.configs.st3215gripper import ST3215GripperConfig


@pytest.fixture
def settings():
    path = Path(__file__).resolve().parents[2] / "configs/gripper_2080.json"
    return json.loads(path.read_text())


def test_2080_trigger_and_independent_servo_settings(settings):
    config = GripperConfig.model_validate(settings)
    assert (config.trigger.press_deg, config.trigger.release_deg) == (19.5, 24.26)
    assert config.trigger.release_delay_s == 1.0
    assert config.calibration.width(287) == 0
    assert config.calibration.width(1339) == 178
    params = config.servo_config()
    assert params == ST3215GripperConfig(287, 1339, 400, 20, 200, 110 / 178)
    assert params.target_open_count == 937
    assert params.grip_count == 187
    params.closed_count = 1910
    assert config.servo_config().closed_count == 287


@pytest.mark.parametrize("target, expected", [(89, 813), (110, 937), (178, 1339)])
def test_working_open_target_tracks_configured_width(settings, target, expected):
    settings["calibration"]["target_open_mm"] = target
    config = GripperConfig.model_validate(settings)
    assert config.servo_config().target_open_count == expected
    assert config.calibration.width(expected) == pytest.approx(target, abs=0.1)


@pytest.mark.parametrize("target", [-1, 0, 178.1])
def test_reject_working_target_outside_mechanical_range(settings, target):
    settings["calibration"]["target_open_mm"] = target
    with pytest.raises(ValidationError):
        GripperConfig.model_validate(settings)


@pytest.mark.parametrize(
    "field",
    ["calibration", "manage_follower", "open_on_start", "master_spring", "trigger"],
)
def test_follow_requires_explicit_controls(settings, field):
    del settings[field]
    with pytest.raises(ValidationError):
        GripperConfig.model_validate(settings)


@pytest.mark.parametrize(
    "press, release",
    [(10, 24), (20, 20), (24, 20), (19.5, 55.5), (19.5, float("nan"))],
)
def test_reject_invalid_thresholds(settings, press, release):
    settings["trigger"] = {"press_deg": press, "release_deg": release}
    with pytest.raises(ValidationError):
        GripperConfig.model_validate(settings)


def test_release_delay_defaults_to_one_second(settings):
    del settings["trigger"]["release_delay_s"]
    assert GripperConfig.model_validate(settings).trigger.release_delay_s == 1.0


@pytest.mark.parametrize("delay", [-1, float("inf"), float("nan")])
def test_reject_invalid_release_delay(settings, delay):
    settings["trigger"]["release_delay_s"] = delay
    with pytest.raises(ValidationError):
        GripperConfig.model_validate(settings)


@pytest.mark.parametrize(
    "field, value",
    [("speed", 0), ("speed", 32768), ("acceleration", 0), ("acceleration", 255)],
)
def test_reject_invalid_motion_parameters(settings, field, value):
    settings[field] = value
    with pytest.raises(ValidationError):
        GripperConfig.model_validate(settings)


@pytest.mark.parametrize(
    "field", ["squeeze", "fast_follow", "position_enables_torque", "grip_on_contact"]
)
def test_reject_legacy_follow_fields(settings, field):
    settings[field] = False
    with pytest.raises(ValidationError, match="extra_forbidden"):
        GripperConfig.model_validate(settings)


def test_observe_needs_no_calibration_and_rejects_control(settings):
    raw = dict(mode="observe", port=settings["port"], servo_id=1)
    config = GripperConfig.model_validate(raw)
    assert config.servo_config() == ST3215GripperConfig(0, 4095, 400, 20, 0)
    for key in ("manage_follower", "open_on_start", "master_spring", "trigger"):
        with pytest.raises(ValidationError):
            GripperConfig.model_validate({**raw, key: settings[key]})


def test_config_status_rejects_old_mapping_and_unsafe_file(
    settings, monkeypatch, tmp_path
):
    path = tmp_path / "gripper.json"
    monkeypatch.setenv("VLA_GRIPPER_CONFIG", str(path))
    path.write_text(json.dumps(settings))
    path.chmod(0o620)
    assert gripper_status()["gripper_mode"] == "invalid"
    path.chmod(0o600)
    assert gripper_status()["gripper_mode"] == "follow"
    settings["calibration"]["master_travel_offset_mm"] = 25.0
    path.write_text(json.dumps(settings))
    assert gripper_status()["gripper_mode"] == "invalid"
