"""验证采集文件到左臂目标的读取，不创建驱动或连接设备。"""

import json

import pytest

from vla_datacenter.utils.storage import (
    ReplayFrame,
    Storage,
    StorageWriter,
    read_left_trajectory,
)

KEY = "20261228T090148Z-4192bc75a1"
LEFT = [0, 0.12, -0.45, 1.2, 0.1, 0.2, 0]
OPEN = {"mode": "follow", "grip_requested": False, "release_pending": False}
GRIP = {**OPEN, "grip_requested": True}
PENDING = {**OPEN, "release_pending": True}


@pytest.fixture
def recording(tmp_path):
    writer = StorageWriter(tmp_path, KEY)
    writer.create([])
    writer.write_samples(
        (
            {
                "time_ns": stamp,
                "joints": {"left": angles, "right": [9] * 7},
                "gripper": {**grip, "follower_goal": 188, "command_count": 938},
            },
            {},
        )
        for stamp, angles, grip in [
            (100, LEFT, GRIP),
            (20_000_120, LEFT, PENDING),
            (40_000_100, [0.01, *LEFT[1:]], OPEN),
        ]
    )
    writer.write_manifest(
        {
            "format": 1,
            "session": KEY,
            "status": "complete",
            "samples": writer.count,
            "started_ns": 100,
            "ended_ns": 40_000_100,
            "target_hz": 50,
            "units": {"joints": "rad", "depth": "mm"},
        }
    )
    return Storage(tmp_path)


def test_keeps_every_left_sample_in_order_independent_of_images(recording):
    trajectory = read_left_trajectory(recording, KEY)
    recording.remove_directory(KEY)
    assert trajectory == (
        ReplayFrame(tuple(LEFT), 0),
        ReplayFrame(tuple(LEFT), 0),
        ReplayFrame((0.01, *LEFT[1:]), 1),
    )
    assert all(type(frame.opening) is int for frame in trajectory)


@pytest.mark.parametrize(("initial", "expected"), [(OPEN, 1), (GRIP, 0)])
def test_pending_frames_keep_the_last_target(recording, initial, expected):
    path = recording.root / KEY / "samples.jsonl"
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    rows[0]["gripper"] = initial
    rows[-1]["gripper"] = PENDING
    path.write_text("".join(json.dumps(row) + "\n" for row in rows))
    assert [f.opening for f in read_left_trajectory(recording, KEY)] == [expected] * 3


@pytest.mark.parametrize(
    "changes",
    [
        {"format": 2},
        {"session": "another"},
        {"status": "recording"},
        {"status": "incomplete"},
        {"error": "采集失败"},
        {"samples": 0},
        {"samples": 2},
        {"samples": 4},
        {"ended_ns": None},
        {"started_ns": 101},
        {"ended_ns": 40_000_099},
        {"target_hz": 30},
        {"target_hz": "50"},
        {"units": None},
        {"units": {"joints": "deg"}},
    ],
)
def test_requires_complete_matching_50hz_radian_manifest(recording, changes):
    recording.update_json(KEY, "manifest.json", lambda raw: raw.update(changes))
    with pytest.raises(ValueError):
        read_left_trajectory(recording, KEY)


@pytest.mark.parametrize(
    "invalid",
    [
        b"{",
        b"",
        b"[]",
        b"{}",
        {"joints": {"right": LEFT}},
        {"time_ns": 20_000_120},
        {"time_ns": 20_000_119},
        {"gripper": None},
        {"gripper": {"mode": "follow", "grip_requested": True}},
        {"gripper": {**OPEN, "mode": "observe"}},
        {"gripper": {**OPEN, "grip_requested": 1}},
        {"gripper": {**OPEN, "release_pending": "false"}},
        {"gripper": {**GRIP, "release_pending": True}},
        *[
            {"joints": {"left": angles}}
            for angles in (
                [0] * 6,
                [0] * 8,
                [0] * 6 + [True],
                [0] * 6 + ["1"],
                [0] * 6 + [float("nan")],
                [0] * 6 + [float("inf")],
            )
        ],
    ],
)
def test_invalid_last_sample_rejects_entire_trajectory(recording, invalid):
    path = recording.root / KEY / "samples.jsonl"
    lines = path.read_bytes().splitlines()
    if isinstance(invalid, dict):
        invalid = json.dumps({**json.loads(lines[-1]), **invalid}).encode()
    path.write_bytes(b"\n".join([*lines[:-1], invalid]) + b"\n")
    with pytest.raises(ValueError, match="第 3 帧"):
        read_left_trajectory(recording, KEY)


def test_first_gripper_action_must_be_known(recording):
    path = recording.root / KEY / "samples.jsonl"
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    rows[0]["gripper"] = PENDING
    path.write_text("".join(json.dumps(row) + "\n" for row in rows))
    with pytest.raises(ValueError, match="第 1 帧"):
        read_left_trajectory(recording, KEY)


@pytest.mark.parametrize("name", ["manifest.json", "samples.jsonl"])
def test_missing_or_linked_file_is_rejected(recording, name):
    path = recording.root / KEY / name
    moved = path.rename(recording.root / name)
    with pytest.raises(FileNotFoundError):
        read_left_trajectory(recording, KEY)
    path.symlink_to(moved)
    with pytest.raises(ValueError):
        read_left_trajectory(recording, KEY)
    with pytest.raises(ValueError):
        read_left_trajectory(recording, "../" + KEY)
