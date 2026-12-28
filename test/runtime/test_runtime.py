"""运行环境与 HTTP 分离，设备在显式操作时才启动。"""

import subprocess
import sys
from unittest.mock import Mock

import pytest
from fastapi.testclient import TestClient

from vla_datacenter.api.app import create_app
from vla_datacenter.runtime import Runtime
from vla_datacenter.runtime.arm import ArmManager
from vla_datacenter.runtime.camera import CameraHub, CameraManager
from vla_datacenter.runtime.collection import CollectionManager
from vla_datacenter.runtime.data import DataManager
from vla_datacenter.runtime.gripper import GripperManager
from vla_datacenter.runtime.motion import MotionManager
from vla_datacenter.runtime.resources import Conflict, ResourceManager


def test_runtime_import_and_context_do_not_require_http_or_hardware():
    subprocess.run(
        [
            sys.executable,
            "-c",
            """
import sys
from vla_datacenter.runtime import Runtime

with Runtime() as runtime:
    assert runtime.arm_manager.left.side == 'left'
    assert runtime.arm_manager.right.side == 'right'
    assert runtime.motion_manager.replay_status()['state'] == 'idle'
unused = {'fastapi', 'uvicorn', 'can', 'pyagxarm', 'pyorbbecsdk', 'serial', 'cv2'}
assert not unused & sys.modules.keys()
""",
        ],
        check=True,
    )


def test_each_runtime_has_independent_managers_and_commands():
    managers = {
        "arm_manager": ArmManager,
        "gripper_manager": GripperManager,
        "camera_manager": CameraManager,
        "motion_manager": MotionManager,
        "collection_manager": CollectionManager,
        "data_manager": DataManager,
        "resource_manager": ResourceManager,
    }
    with Runtime() as first, Runtime() as second:
        for name, cls in managers.items():
            assert isinstance(getattr(first, name), cls)
            assert getattr(first, name) is not getattr(second, name)
        assert first.arm_manager.left is not first.arm_manager.right
        assert first.arm_manager.resources is first.resource_manager
        with first.resource_manager.manual_arm():
            with pytest.raises(Conflict):
                first.camera_manager.set_preview(False)
            with second.resource_manager.manual_arm():
                assert not second.resource_manager.closed
    assert first.resource_manager.closed and second.resource_manager.closed


def test_lifespan_reuses_runtime_across_requests_and_replaces_it_on_restart():
    hub = Mock(spec=CameraHub)
    hub.status.return_value = {"wrist": False}
    pair_factory = Mock()
    factory = Mock(side_effect=lambda: Runtime(cameras=hub, pair_factory=pair_factory))
    app = create_app(runtime_factory=factory)
    factory.assert_not_called()
    assert not hasattr(app.state, "collection")
    with TestClient(app) as client:
        runtime = client.app_state["runtime"]
        assert client.get("/health").status_code == 200
        assert client.get("/api/collection/state").json()["state"] == "idle"
        assert client.get("/api/collection/cameras/wrist").status_code == 503
        hub.start.assert_not_called()
        pair_factory.assert_not_called()
        factory.assert_called_once_with()
        response = client.post(
            "/api/collection/actions/preview_on",
            json={"session": None, "confirmed": True},
        )
        assert response.status_code == 202
        hub.start.assert_called_once_with()
        hub.stop.assert_not_called()
    hub.stop.assert_called_once_with()
    assert runtime.resource_manager.closed
    with pytest.raises(Conflict, match="关闭"):
        runtime.camera_manager.set_preview(True)
    with pytest.raises(Conflict, match="关闭"):
        runtime.motion_manager.start_shadow(confirmed=True)
    with pytest.raises(Conflict, match="关闭"):
        runtime.motion_manager.start_replay(
            "20261228T090148Z-4192bc75a1", confirmed=True
        )
    with pytest.raises(Conflict, match="关闭"):
        runtime.collection_manager.start()
    with pytest.raises(Conflict, match="关闭"):
        runtime.arm_manager.check_control("left")
    pair_factory.assert_not_called()
    with TestClient(app) as client:
        assert client.app_state["runtime"] is not runtime
        assert not client.app_state["runtime"].resource_manager.closed
        assert factory.call_count == 2


def test_sampling_is_lazy_and_session_guard_applies_to_all_commands():
    hub = Mock(spec=CameraHub)
    pair_factory, snapshot = Mock(), Mock()
    with Runtime(cameras=hub, pair_factory=pair_factory) as runtime:
        runtime.collection_manager.on_sample(snapshot, None)
        snapshot.assert_not_called()
        hub.frames.assert_not_called()
        with pytest.raises(Conflict, match="会话已变化"):
            runtime.collection_manager.start(session="stale")
        with pytest.raises(Conflict, match="会话已变化"):
            runtime.camera_manager.set_preview(True, session="stale")
        with pytest.raises(Conflict, match="会话已变化"):
            runtime.motion_manager.start_shadow(confirmed=True, session="stale")
        hub.start.assert_not_called()
        pair_factory.assert_not_called()
