"""只在临时目录测试左爪标定持久化，不访问硬件或现场配置。"""

import json
import os
import stat
from pathlib import Path

import pytest

from vla_datacenter.configs.gripper import (
    GripperConfigChanged,
    gripper_status,
    load_gripper_config,
    read_gripper_config_snapshot,
    save_gripper_calibration,
    save_gripper_speed,
)

_RESULT = dict(closed_count=1800, open_count=2610, offset_raw=23)


@pytest.fixture
def site(tmp_path, monkeypatch):
    config = Path(__file__).resolve().parents[2] / "configs/gripper_2080.json"
    data = json.loads(config.read_bytes())
    # 现场文件可能使用顶层或嵌套模型的默认值，也可能包含非默认参数。
    del data["speed"], data["trigger"]["release_delay_s"]
    data["acceleration"] = 15
    path = tmp_path / "gripper.json"
    path.write_text(json.dumps(data))
    path.chmod(0o600)
    monkeypatch.setenv("VLA_GRIPPER_CONFIG", str(path))
    return path


def test_no_config_has_no_snapshot(monkeypatch):
    monkeypatch.delenv("VLA_GRIPPER_CONFIG", raising=False)
    assert read_gripper_config_snapshot() is None
    assert load_gripper_config() is None


@pytest.mark.parametrize("mode", [0o600, 0o640])
def test_atomic_save_only_changes_three_fields(site, mode):
    site.chmod(mode)
    before = site.stat()
    expected = json.loads(site.read_bytes())
    expected["calibration"].update(_RESULT)
    snapshot = read_gripper_config_snapshot()
    assert snapshot.path == site
    assert snapshot.config == load_gripper_config()
    saved = save_gripper_calibration(snapshot, **_RESULT)
    assert saved == read_gripper_config_snapshot()
    assert saved.revision != snapshot.revision
    assert saved.config == load_gripper_config()
    assert saved.config.servo_config().closed_count == 1800
    assert json.loads(site.read_bytes()) == expected
    assert stat.S_IMODE(site.stat().st_mode) == mode
    assert site.stat().st_ino != before.st_ino
    assert list(site.parent.iterdir()) == [site]
    with pytest.raises(GripperConfigChanged):
        save_gripper_calibration(snapshot, **_RESULT)


@pytest.mark.parametrize("initial_speed", [None, 400])
def test_save_speed_only_updates_top_level_speed(site, initial_speed):
    expected = json.loads(site.read_bytes())
    if initial_speed is not None:
        expected["speed"] = initial_speed
    del expected["calibration"]["target_open_mm"], expected["target_close_s"]
    site.write_text(json.dumps(expected))
    site.chmod(0o640)
    before = site.stat()
    snapshot = read_gripper_config_snapshot()
    saved = save_gripper_speed(snapshot, speed=1050)
    assert saved == read_gripper_config_snapshot()
    assert saved.config.target_close_s == 1.0
    assert saved.config.servo_config().speed == 1050
    assert saved.revision != snapshot.revision
    assert json.loads(site.read_bytes()) == {**expected, "speed": 1050}
    assert site.stat().st_ino != before.st_ino
    assert stat.S_IMODE(site.stat().st_mode) == 0o640
    assert list(site.parent.iterdir()) == [site]


@pytest.mark.parametrize("speed", [0, -1, 32768, True, 500.5, "500", None])
def test_invalid_speed_preserves_original(site, speed):
    raw = site.read_bytes()
    with pytest.raises(ValueError):
        save_gripper_speed(read_gripper_config_snapshot(), speed=speed)
    assert site.read_bytes() == raw
    assert list(site.parent.iterdir()) == [site]


def test_speed_and_position_saves_reject_each_others_stale_snapshots(site):
    initial = read_gripper_config_snapshot()
    measured = save_gripper_calibration(initial, **_RESULT)
    with pytest.raises(GripperConfigChanged):
        save_gripper_speed(initial, speed=1050)
    assert read_gripper_config_snapshot() == measured
    saved = save_gripper_speed(measured, speed=1050)
    with pytest.raises(GripperConfigChanged):
        save_gripper_calibration(measured, **_RESULT)
    assert read_gripper_config_snapshot() == saved
    assert saved.config.calibration == measured.config.calibration


@pytest.mark.parametrize(
    "changes",
    [
        {"closed_count": 2300},
        {"open_count": 4096},
        {"offset_raw": -1},
        {"offset_raw": True},
    ],
)
def test_invalid_result_preserves_original(site, changes):
    raw = site.read_bytes()
    with pytest.raises(ValueError):
        save_gripper_calibration(read_gripper_config_snapshot(), **(_RESULT | changes))
    assert site.read_bytes() == raw
    assert list(site.parent.iterdir()) == [site]


def test_changed_config_path_with_same_contents_is_rejected(site, monkeypatch):
    snapshot = read_gripper_config_snapshot()
    other = site.with_name("new.json")
    other.write_bytes(site.read_bytes())
    other.chmod(0o600)
    monkeypatch.setenv("VLA_GRIPPER_CONFIG", str(other))
    assert read_gripper_config_snapshot().revision != snapshot.revision
    with pytest.raises(GripperConfigChanged):
        save_gripper_calibration(snapshot, **_RESULT)
    assert site.read_bytes() == other.read_bytes()


def test_deleted_config_is_not_recreated(site):
    snapshot = read_gripper_config_snapshot()
    site.unlink()
    with pytest.raises(GripperConfigChanged):
        save_gripper_calibration(snapshot, **_RESULT)
    assert not site.exists()


def test_directory_lock_conflict_rejects_concurrent_save(site):
    import fcntl

    snapshot = read_gripper_config_snapshot()
    directory = os.open(site.parent, os.O_DIRECTORY | os.O_RDONLY)
    try:
        fcntl.flock(directory, fcntl.LOCK_EX | fcntl.LOCK_NB)
        with pytest.raises(GripperConfigChanged, match="正在保存"):
            save_gripper_calibration(snapshot, **_RESULT)
        with pytest.raises(GripperConfigChanged, match="正在保存"):
            save_gripper_speed(snapshot, speed=1050)
    finally:
        os.close(directory)
    assert read_gripper_config_snapshot() == snapshot
    save_gripper_calibration(snapshot, **_RESULT)


def test_save_respects_read_only_config_in_writable_directory(site, monkeypatch):
    snapshot = read_gripper_config_snapshot()
    monkeypatch.setattr(os, "access", lambda path, mode: False)
    with pytest.raises(PermissionError):
        save_gripper_calibration(snapshot, **_RESULT)
    with pytest.raises(PermissionError):
        save_gripper_speed(snapshot, speed=1050)
    assert read_gripper_config_snapshot() == snapshot
    assert list(site.parent.iterdir()) == [site]


@pytest.mark.parametrize("unsafe", ["permissions", "link", "oversize"])
def test_unsafe_file_is_not_used_by_loader_or_writer(site, unsafe):
    snapshot = read_gripper_config_snapshot()
    if unsafe == "permissions":
        site.chmod(0o620)
    elif unsafe == "link":
        target = site.rename(site.with_name("other.json"))
        site.symlink_to(target)
    else:
        site.write_bytes(site.read_bytes().ljust(16385))
    before = site.read_bytes()
    assert gripper_status()["gripper_mode"] == "invalid"
    with pytest.raises((RuntimeError, OSError)):
        save_gripper_calibration(snapshot, **_RESULT)
    assert site.read_bytes() == before


def test_config_edited_during_write_is_not_overwritten(site, monkeypatch):
    snapshot = read_gripper_config_snapshot()
    updated = json.loads(site.read_bytes())
    updated["servo_id"] = 7
    sync = os.fsync

    def edit_during_sync(fd):
        sync(fd)
        site.write_text(json.dumps(updated))

    monkeypatch.setattr(os, "fsync", edit_during_sync)
    with pytest.raises(GripperConfigChanged):
        save_gripper_calibration(snapshot, **_RESULT)
    assert json.loads(site.read_bytes()) == updated
    assert list(site.parent.iterdir()) == [site]


def test_replace_failure_preserves_original_and_removes_temporary_file(
    site, monkeypatch
):
    def fail(src, dst):
        assert src.parent == dst.parent == site.parent
        raise OSError("模拟磁盘错误")

    monkeypatch.setattr(os, "replace", fail)
    before = site.read_bytes()
    with pytest.raises(OSError, match="模拟磁盘错误"):
        save_gripper_calibration(read_gripper_config_snapshot(), **_RESULT)
    assert site.read_bytes() == before
    assert list(site.parent.iterdir()) == [site]
