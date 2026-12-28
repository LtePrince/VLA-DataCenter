"""数据管理只操作临时采集目录，不连接相机和机械臂。"""

import asyncio
import json
from io import BytesIO
from zipfile import ZipFile

import pytest
from fastapi.testclient import TestClient
from starlette.requests import ClientDisconnect

from vla_datacenter.api.app import create_app
from vla_datacenter.api.data import _DownloadResponse
from vla_datacenter.runtime.collection import CollectionManager
from vla_datacenter.runtime.recording import Recording

URL = "/api/recordings"
FIRST = "20261226T124559Z-390b511c66"
SECOND = "20261227T101234Z-3a9284bf00"
CONFIRM = {"confirmed": True}


@pytest.fixture
def rig(tmp_path, monkeypatch):
    root = tmp_path / "recordings"
    monkeypatch.setenv("VLA_DATA_DIR", str(root))
    active = {"session": None, "closing": False, "ep": 8, "ep_time": 1.3}
    monkeypatch.setattr(CollectionManager, "status", lambda self: active.copy())
    with TestClient(create_app()) as client:
        yield client, root, active


def record(root, key=FIRST, status="complete"):
    folder = root / key
    folder.mkdir(parents=True)
    start = 1_798_380_000_000_000_000 + (0 if key == FIRST else 90_000_000_000)
    meta = dict(
        format=1,
        session=key,
        status=status,
        started_ns=start,
        ended_ns=None if status == "recording" else start + 2_250_000_000,
        samples=12,
        error="磁盘空间不足" if status == "incomplete" else None,
    )
    (folder / "manifest.json").write_text(json.dumps(meta))
    (folder / "samples.jsonl").write_bytes(b'{"time_ns": 1234}\n' * 12)
    for camera, ext in (("wrist", "jpg"), ("gemini", "jpg"), ("depth", "png")):
        (folder / camera).mkdir()
        (folder / camera / f"1234.{ext}").write_bytes(b"frame")
    return folder


def delete(client, key=FIRST, body=CONFIRM, **kwargs):
    return client.request("DELETE", f"{URL}/{key}", json=body, **kwargs)


def test_empty_disk_and_writer_share_root_without_creating_it(rig):
    client, root, _ = rig
    reply = client.get(URL)
    assert reply.headers["cache-control"] == "no-store"
    data = reply.json()
    assert data["recordings"] == []
    assert data["disk"]["total_bytes"] >= data["disk"]["free_bytes"] > 0
    assert Recording({}, lambda _: None).path.parent == root
    assert not root.exists()


def test_interrupted_recording_from_writer_is_downloadable(rig):
    client, root, _ = rig
    writer = Recording({}, lambda _: None)
    writer.start()
    writer.stop("演示中断")
    writer.join()
    (row,) = client.get(URL).json()["recordings"]
    assert row["session_id"] == writer.id
    assert (row["status"], row["error"], row["samples"]) == (
        "incomplete",
        "演示中断",
        0,
    )
    download = client.get(f"{URL}/{writer.id}/download")
    with ZipFile(BytesIO(download.content)) as archive:
        manifest = f"{writer.id}/manifest.json"
        assert archive.read(manifest) == (root / manifest).read_bytes()


def test_list_sorted_complete_incomplete_and_hidden_directories(rig):
    client, root, _ = rig
    folder = record(root)
    record(root, SECOND, "incomplete")
    (root / "unrelated").mkdir()
    (root / "20261227T101235Z-deadbeef01").symlink_to(folder)
    rows = client.get(URL).json()["recordings"]
    assert [row["session_id"] for row in rows] == [SECOND, FIRST]
    assert rows[0]["error"] == "磁盘空间不足"
    assert rows[0]["status"] == "incomplete"
    assert rows[0]["can_download"] and rows[0]["can_delete"]
    assert rows[1] == client.get(f"{URL}/{FIRST}").json()
    assert rows[1]["duration_s"] == 2.25
    assert rows[1]["samples"] == 12
    assert rows[1]["size_bytes"] == sum(
        p.stat().st_size for p in folder.rglob("*") if p.is_file()
    )
    assert delete(client, "unrelated").status_code == 422
    assert (root / "unrelated").is_dir()


@pytest.mark.parametrize("closing", [False, True])
def test_writer_owns_session_until_finished_even_if_manifest_complete(rig, closing):
    client, root, active = rig
    record(root)
    record(root, SECOND, "complete" if closing else "recording")
    active.update(session=SECOND, closing=closing)
    row = client.get(f"{URL}/{SECOND}").json()
    assert row["status"] == ("saving" if closing else "recording")
    assert (row["samples"], row["duration_s"], row["ended_ns"]) == (8, 1.3, None)
    assert not row["can_download"] and not row["can_delete"]
    assert client.get(f"{URL}/{SECOND}/download").status_code == 409
    assert delete(client, SECOND).status_code == 409
    batch = {"session_ids": [FIRST, SECOND], **CONFIRM}
    assert client.post(f"{URL}/delete", json=batch).status_code == 409
    assert (root / FIRST).is_dir() and (root / SECOND).is_dir()


@pytest.mark.parametrize("fault", ["missing", "broken", "id", "orphan", "link"])
def test_abnormal_session_is_visible_and_batch_preflight_preserves_others(rig, fault):
    client, root, _ = rig
    record(root)
    folder = record(root, SECOND, "recording" if fault == "orphan" else "complete")
    manifest = folder / "manifest.json"
    if fault == "missing":
        manifest.unlink()
    elif fault == "broken":
        manifest.write_text("{")
    elif fault == "id":
        manifest.write_bytes((root / FIRST / "manifest.json").read_bytes())
    elif fault == "link":
        (folder / "wrist" / "link.jpg").symlink_to(root / FIRST / "samples.jsonl")
    row = client.get(f"{URL}/{SECOND}").json()
    assert row["status"] == "abnormal" and row["error"]
    assert not row["can_download"] and not row["can_delete"]
    body = {"session_ids": [FIRST, SECOND]}
    assert client.post(f"{URL}/download", json=body).status_code == 409
    assert client.post(f"{URL}/delete", json=body | CONFIRM).status_code == 409
    assert client.get(f"{URL}/{FIRST}").json()["can_delete"]
    assert (folder / "samples.jsonl").is_file()


def test_single_and_batch_archives_preserve_exact_names_and_data(rig):
    client, root, _ = rig
    record(root)
    record(root, SECOND, "incomplete")
    single = client.get(f"{URL}/{FIRST}/download")
    batch = client.post(f"{URL}/download", json={"session_ids": [SECOND, FIRST]})
    for reply, ids, name in (
        (single, [FIRST], FIRST),
        (batch, [FIRST, SECOND], "recordings-2"),
    ):
        assert reply.headers["content-type"] == "application/zip"
        assert (
            reply.headers["content-disposition"] == f'attachment; filename="{name}.zip"'
        )
        assert reply.headers["cache-control"] == "no-store"
        with ZipFile(BytesIO(reply.content)) as archive:
            assert archive.testzip() is None
            assert {
                p: archive.read(p) for p in archive.namelist() if not p.endswith("/")
            } == {
                str(p.relative_to(root)): p.read_bytes()
                for key in ids
                for p in (root / key).rglob("*")
                if p.is_file()
            }
    assert not list(root.glob("*.zip"))
    assert delete(client).json() == {"deleted": [FIRST]}
    assert not (root / FIRST).exists() and (root / SECOND).is_dir()


def test_overlapping_downloads_block_only_selected_directories(rig):
    client, root, _ = rig
    record(root)
    record(root, SECOND)
    data = client.app_state["runtime"].data_manager
    with data.download([FIRST]):
        with data.download([FIRST]) as stream:
            assert next(stream).startswith(b"PK")
            row = client.get(f"{URL}/{FIRST}").json()
            assert row["downloading"] and row["can_download"] and not row["can_delete"]
        assert delete(client).status_code == 409
        assert delete(client, SECOND).status_code == 200
    assert delete(client).status_code == 200


def test_client_disconnect_releases_download_before_archive_is_consumed(rig):
    client, root, _ = rig
    record(root)
    response = _DownloadResponse(client.app_state["runtime"].data_manager, [FIRST])

    async def disconnect(message):
        raise OSError("disconnected")

    with pytest.raises(ClientDisconnect):
        asyncio.run(
            response(
                {"type": "http", "asgi": {"spec_version": "2.4"}}, None, disconnect
            )
        )
    assert delete(client).status_code == 200


def test_deletion_is_explicit_same_origin_and_rechecks_whole_batch(rig):
    client, root, _ = rig
    record(root)
    assert delete(client, body={"confirmed": False}).status_code == 409
    assert delete(client, body={"confirmed": 1}).status_code == 422
    assert delete(client, body={**CONFIRM, "path": ".."}).status_code == 422
    assert delete(client, headers={"origin": "https://example.org"}).status_code == 403
    assert client.get(f"{URL}?dir=..").status_code == 400
    assert client.post(f"{URL}/delete", content="{}").status_code == 415
    for ids in ([], [FIRST, FIRST], ["../outside"], ["/tmp"], ["."], [FIRST + "/x"]):
        body = {**CONFIRM, "session_ids": ids}
        assert client.post(f"{URL}/delete", json=body).status_code == 422
    body = {**CONFIRM, "session_ids": [FIRST, SECOND]}
    assert client.post(f"{URL}/delete", json=body).status_code == 404
    assert (root / FIRST).exists()
    record(root, SECOND, "incomplete")
    assert client.post(f"{URL}/delete", json=body).json() == {
        "deleted": [FIRST, SECOND]
    }
    assert client.get(URL).json()["recordings"] == []
    assert delete(client).status_code == 404
