"""录制文件写入测试，所有目录由 pytest 临时创建。"""

import json
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from vla_datacenter.utils.storage import Storage, StorageWriter, writer


def test_manifest_and_samples_round_trip_through_storage(tmp_path, monkeypatch):
    output = StorageWriter(tmp_path, "trial")
    assert not output.path.exists()
    output.create(["wrist", "depth"])
    output.write_manifest({"status": "recording", "product": "午餐肉"})
    source = Storage(tmp_path)
    assert source.read_json("trial", "manifest.json")["product"] == "午餐肉"
    sync = Mock()
    monkeypatch.setattr(writer.os, "fsync", sync)
    images = {("wrist", "1.jpg"): b"rgb", ("depth", "2.png"): b"raw"}
    output.write_samples([({"time_ns": 3}, images), ({"time_ns": 4}, {})])
    sync.assert_called_once()
    final = {"status": "complete", "samples": output.count}
    output.write_manifest(final)
    assert source.read_json("trial", "manifest.json") == final
    assert not (output.path / ".manifest.tmp").exists()
    assert source.read_bytes("trial", "wrist", "1.jpg") == b"rgb"
    assert source.read_bytes("trial", "depth", "2.png") == b"raw"
    assert [json.loads(line) for line in source.lines("trial", "samples.jsonl")] == [
        {"time_ns": 3},
        {"time_ns": 4},
    ]
    assert output.count == 2
    with pytest.raises(FileExistsError):
        output.create(["wrist"])
    with pytest.raises(FileExistsError):
        output.write_samples([])


def test_low_disk_blocks_session_and_rechecks_after_50_samples(tmp_path, monkeypatch):
    output = StorageWriter(tmp_path, "trial")
    low = SimpleNamespace(free=1024**3 - 1)
    ok = SimpleNamespace(free=1024**3)
    usage = Mock(side_effect=[low, ok, ok, low])
    monkeypatch.setattr(writer.shutil, "disk_usage", usage)
    with pytest.raises(RuntimeError, match="1 GiB"):
        output.create([])
    assert not output.path.exists()
    output.create([])
    with pytest.raises(RuntimeError, match="1 GiB"):
        output.write_samples(({"index": i}, {}) for i in range(51))
    assert output.count == 50
    lines = (output.path / "samples.jsonl").read_text().splitlines()
    assert len(lines) == 50 and json.loads(lines[-1]) == {"index": 49}


def test_failed_image_write_does_not_overwrite_or_append_sample(tmp_path):
    output = StorageWriter(tmp_path, "trial")
    output.create(["depth"])
    with pytest.raises(FileExistsError):
        output.write_samples(
            [
                ({"index": 1}, {("depth", "1.png"): b"first"}),
                ({"index": 2}, {("depth", "1.png"): b"second"}),
            ]
        )
    assert output.count == 1
    assert (output.path / "depth" / "1.png").read_bytes() == b"first"
    assert json.loads((output.path / "samples.jsonl").read_text()) == {"index": 1}
