"""在隔离的临时目录中测试文件访问、流式归档和删除。"""

import io
import os
import shutil
import zipfile

import pytest

from vla_datacenter.utils.storage import Storage, archive, filesystem


@pytest.fixture
def disk(tmp_path):
    root = tmp_path / "root"
    (root / "A").mkdir(parents=True)
    return Storage(root)


def test_missing_root_uses_existing_volume_without_creating_directories(tmp_path):
    disk = Storage(tmp_path / "not-yet" / "created")
    assert disk.list_directories() == []
    assert disk.disk_usage().total == shutil.disk_usage(tmp_path).total
    assert disk.disk_usage().free > 0
    assert not disk.root.exists()


def test_read_json_and_list_real_children_only(disk):
    folder = disk.root / "A"
    (folder / "child").mkdir()
    (disk.root / "B").mkdir()
    (disk.root / "file").touch()
    (disk.root / "alias").symlink_to(folder)
    (folder / "info.json").write_text('{"key": "测试"}', encoding="utf-8")
    assert disk.list_directories() == ["A", "B"]
    assert disk.read_json("A", "info.json") == {"key": "测试"}
    with pytest.raises(FileNotFoundError):
        disk.read_json("A", "absent")
    with pytest.raises(FileNotFoundError):
        disk.read_json("absent", "info.json")
    with pytest.raises(ValueError):
        disk.read_json("alias", "info.json")


@pytest.mark.parametrize("raw", [b"broken", b"[]", b"null", b"\xff"])
def test_json_must_be_object(disk, raw):
    (disk.root / "A" / "info.json").write_bytes(raw)
    with pytest.raises(ValueError):
        disk.read_json("A", "info.json")


@pytest.mark.parametrize(
    "name", ["", ".", "..", "../A", "/A", "A/B", "A\\B", "C:A", "A\0"]
)
def test_refuse_path_components(disk, name):
    with pytest.raises(ValueError):
        disk.read_json("A", name)
    with pytest.raises(ValueError):
        disk.read_json(name, "info.json")
    with pytest.raises(ValueError):
        disk.validate_directory(name)
    with pytest.raises(ValueError):
        list(disk.archive([name]))
    with pytest.raises(ValueError):
        disk.remove_directory(name)
    assert disk.list_directories() == ["A"]


def test_archive_many_directories_and_remove_exactly_one(disk):
    a = disk.root / "A"
    (a / "empty").mkdir()
    (a / "img").mkdir()
    payload = bytes(range(256)) * 4096
    (a / "img" / "帧.png").write_bytes(payload)
    (a / "zero").touch()
    (disk.root / "B").mkdir()
    assert disk.directory_size("A") == len(payload)
    assert disk.directory_size("B") == 0
    disk.validate_directory("A")
    disk.validate_directory("B")
    chunks = list(disk.archive(["A", "B"]))
    assert len(chunks) > 1
    assert all(isinstance(c, bytes) and 0 < len(c) <= archive._CHUNK for c in chunks)
    with zipfile.ZipFile(io.BytesIO(b"".join(chunks))) as z:
        assert z.testzip() is None
        assert set(z.namelist()) == {
            "A/",
            "A/empty/",
            "A/img/",
            "A/img/帧.png",
            "A/zero",
            "B/",
        }
        assert z.read("A/img/帧.png") == payload
        assert all(i.compress_type == zipfile.ZIP_STORED for i in z.infolist())
    disk.remove_directory("A")
    assert list(disk.root.iterdir()) == [disk.root / "B"]
    with pytest.raises(FileNotFoundError):
        disk.remove_directory("A")


@pytest.mark.parametrize("names", [[], ["A", "A"]])
def test_empty_or_duplicate_selection_rejected(disk, names):
    with pytest.raises(ValueError):
        list(disk.archive(names))


def test_zip64_for_large_files(disk, monkeypatch):
    monkeypatch.setattr(zipfile, "ZIP64_LIMIT", 512)
    data = b"x" * 1024
    (disk.root / "A" / "large").write_bytes(data)
    with zipfile.ZipFile(io.BytesIO(b"".join(disk.archive(["A"])))) as z:
        assert z.read("A/large") == data
        assert z.getinfo("A/large").extract_version >= 45


def test_closing_download_releases_open_files(disk, monkeypatch):
    real_fdopen = os.fdopen
    streams = []

    def track(fd, mode):
        stream = real_fdopen(fd, mode)
        streams.append(stream)
        return stream

    (disk.root / "A" / "big").write_bytes(b"a" * (archive._CHUNK * 4))
    monkeypatch.setattr(filesystem.os, "fdopen", track)
    chunks = disk.archive(["A"])
    assert next(chunks).startswith(b"PK")
    assert streams[0].tell() < 4 * archive._CHUNK
    chunks.close()
    assert streams[0].closed


@pytest.mark.parametrize("kind", ["link", "dir_link", "hardlink", "fifo", "broken"])
def test_special_file_refused_in_every_operation(disk, tmp_path, kind):
    outside = tmp_path / "outside"
    outside.write_bytes(b'{"external":true}')
    child = disk.root / "A" / "entry"
    if kind == "fifo":
        os.mkfifo(child)
    elif kind == "hardlink":
        child.hardlink_to(outside)
    else:
        child.symlink_to(
            {"link": outside, "dir_link": tmp_path, "broken": tmp_path / "absent"}[kind]
        )
    with pytest.raises(ValueError):
        disk.read_json("A", "entry")
    with pytest.raises(ValueError):
        disk.validate_directory("A")
    with pytest.raises(ValueError):
        disk.directory_size("A")
    with pytest.raises(ValueError):
        list(disk.archive(["A"]))
    with pytest.raises(ValueError):
        disk.remove_directory("A")
    assert outside.read_bytes() == b'{"external":true}'


def test_no_symlinks_in_storage_root(disk, tmp_path):
    (tmp_path / "link").symlink_to(disk.root)
    other = Storage(tmp_path / "link" / "A")
    with pytest.raises(ValueError):
        other.list_directories()
    with pytest.raises(ValueError):
        other.disk_usage()


def test_replaced_directory_after_validation_is_rejected(disk, tmp_path):
    disk.validate_directory("A")
    old = tmp_path / "original"
    (disk.root / "A").rename(old)
    (old / "secret").write_bytes(b"preserve")
    (disk.root / "A").symlink_to(old)
    with pytest.raises(ValueError):
        list(disk.archive(["A"]))
    with pytest.raises(ValueError):
        disk.remove_directory("A")
    assert (old / "secret").read_bytes() == b"preserve"


def test_replaced_file_between_stat_and_open_is_rejected(disk, tmp_path, monkeypatch):
    target = disk.root / "A" / "info"
    target.write_bytes(b"{}")
    other = tmp_path / "outside"
    other.write_bytes(b'{"secret":1}')
    real_open = os.open

    def swap(name, flags, **kwargs):
        if name == "info":
            target.unlink()
            target.symlink_to(other)
        return real_open(name, flags, **kwargs)

    monkeypatch.setattr(filesystem.os, "open", swap)
    with pytest.raises(ValueError):
        list(disk.archive(["A"]))
    assert other.read_bytes() == b'{"secret":1}'


def test_update_json_is_atomic_and_rejects_symlinks(disk, tmp_path, monkeypatch):
    path = disk.root / "A" / "manifest.json"
    path.write_text('{"preserve":1}')
    outside = tmp_path / "outside"
    outside.write_text('{"secret":1}')
    linked = path.with_name("alias")
    linked.symlink_to(outside)
    with pytest.raises(ValueError):
        disk.update_json("A", "alias", dict.clear)
    assert outside.read_text() == '{"secret":1}'

    def no_space(*args, **kwargs):
        raise OSError("disk full")

    monkeypatch.setattr(os, "replace", no_space)
    with pytest.raises(OSError):
        disk.update_json("A", path.name, dict.clear)
    assert path.read_text() == '{"preserve":1}'
    assert set(path.parent.iterdir()) == {path, linked}
