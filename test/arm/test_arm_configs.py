"""用临时配置验证左右臂映射，不连接 CAN。"""

from pathlib import Path
from unittest.mock import Mock

import pytest

from vla_datacenter.configs import ArmConfig, get_arms, load_arms, sdk_profile_for
from vla_datacenter.drivers.arm.control import control_lock
from vla_datacenter.runtime import Runtime
from vla_datacenter.runtime.arm import feedback, parameters
from vla_datacenter.runtime.resources import Conflict


def test_2080_defaults_outside_working_directory(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    monkeypatch.delenv("VLA_CONFIG_DIR", raising=False)
    get_arms.cache_clear()
    arms = get_arms()
    assert arms["left"] == ArmConfig("can_nero_left", "1.23")
    assert arms["right"] == ArmConfig("can_nero_right", "1.11")
    assert arms["left"].sdk_profile == "v121"
    assert arms["right"].sdk_profile == "v111"


@pytest.mark.parametrize(
    ("version", "profile"),
    [
        ("1.11", "v111"),
        ("1.12", "v112"),
        ("1.19", "v112"),
        ("1.20", "v120"),
        ("1.201", "v120"),
        ("1.21", "v121"),
        ("1.23", "v121"),
    ],
)
def test_nero_profile_ranges(version, profile):
    assert sdk_profile_for(version) == profile


@pytest.mark.parametrize(
    "version", [None, 1.23, "", "1.9", "1.10", "1.11x", "1.100", "1.256"]
)
def test_unknown_or_invalid_firmware(version):
    with pytest.raises(ValueError):
        sdk_profile_for(version)


@pytest.fixture
def directory(tmp_path, monkeypatch):
    monkeypatch.setenv("VLA_CONFIG_DIR", str(tmp_path))
    monkeypatch.setenv("STELLAR_LOCK_DIR", str(tmp_path / "locks"))
    for side, channel, version in [
        ("left", "sim_a", "1.11"),
        ("right", "sim_b", "1.23"),
    ]:
        path = tmp_path / f"{side}_arm.toml"
        path.write_text(f'channel = "{channel}"\nfirmware_version = "{version}"\n')
    get_arms.cache_clear()
    yield tmp_path
    get_arms.cache_clear()


@pytest.mark.parametrize(
    "invalid",
    [
        None,
        'channel = "sim_b"\nfirmware_version = "1.11"',
        'channel = "../bad"\nfirmware_version = "1.11"',
        'channel = "test"\nfirmware_version = 1.23',
        'channel = "test"\nfirmware_version = "1.11"\nunknown = 1',
        'channel = "test"',
        "channel =",
    ],
)
def test_bad_config_never_falls_back(directory: Path, invalid):
    path = directory / "left_arm.toml"
    if invalid is None:
        path.unlink()
    else:
        path.write_text(invalid)
    with pytest.raises(ValueError):
        Runtime()


def test_runtime_uses_one_snapshot_for_feedback_queries_and_locks(
    directory, monkeypatch
):
    arms = get_arms()
    assert arms["left"].sdk_profile == "v111"
    assert arms["right"].sdk_profile == "v121"
    with pytest.raises(TypeError):
        arms["left"] = arms["right"]
    runtime = Runtime()
    with control_lock("sim_b"):
        controls = runtime.resource_manager.controls()
        assert controls["right"]["held"] and not controls["left"]["held"]
        with pytest.raises(Conflict, match="sim_b"):
            runtime.resource_manager.require_free()

    # 磁盘改动只能在下次加载时生效，不能影响已经建立的通道和驱动映射。
    (directory / "right_arm.toml").write_text(
        'channel = "sim_c"\nfirmware_version = "1.11"'
    )
    assert load_arms(directory)["right"].channel == "sim_c"
    assert get_arms() is arms
    mock = Mock(side_effect=RuntimeError("offline"))
    monkeypatch.setattr(feedback, "read_feedback", mock)
    monkeypatch.setattr(parameters, "read_parameters", mock)
    monkeypatch.setattr(parameters, "_next_query", {})
    manager = runtime.arm_manager
    for fn in [manager.read_joints, manager.query_parameters]:
        for side in ["left", "right"]:
            with pytest.raises(RuntimeError, match="offline"):
                fn(side)
            mock.assert_called_with(arms[side].channel, arms[side].sdk_profile)
