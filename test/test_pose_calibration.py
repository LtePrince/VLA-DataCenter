"""使用虚拟时钟、双相机样例与内存舵机验证左臂标定。"""

import io
import json
import time
from contextlib import nullcontext
from threading import Event
from types import SimpleNamespace
from unittest.mock import Mock
from zipfile import ZipFile

import pytest
from fastapi.testclient import TestClient

from test.calibration_demo import Demo, create_demo
from test.gripper.test_gripper_2080 import station as station
from vla_datacenter.configs.gripper import GripperConfig
from vla_datacenter.configs.home import CAMDOWN
from vla_datacenter.runtime.calibration import hardware, run
from vla_datacenter.runtime.calibration.archive import IMAGES
from vla_datacenter.runtime.calibration.plan import TARGETS, Window
from vla_datacenter.runtime.gripper.worker import GripperWorker, create_follower
from vla_datacenter.runtime.resources import Conflict

API = "/api/calibration"
AUTO = dict(action="auto", dwell=3, confirmed=True, revision="demo-camdown")


@pytest.fixture()
def service(tmp_path, monkeypatch):
    pack = tmp_path / "demo.zip"
    poses = []
    with ZipFile(pack, "w") as z:
        for pose, q in TARGETS.items():
            poses.append(
                dict(
                    pose=pose,
                    pose_id=pose[1],
                    original=dict(joints_deg=q),
                    rgbd=dict(
                        joints_deg=q,
                        x3_minus_gemini_receipt_ms=0,
                        depth_valid_fraction=1,
                    ),
                )
            )
            for file in [*IMAGES.values(), "original/wrist_540.jpg"]:
                z.writestr(f"poses/{pose}/{file}", pose.encode())
        z.writestr("manifest.json", json.dumps({"poses": poses}))
    app = create_demo(pack, tmp_path / "records")
    clock = SimpleNamespace(t=0)

    def wait(self, delay):
        run.check_stop(self.stop)
        clock.t += delay
        time.sleep(0)

    monkeypatch.setattr(Demo, "wait", wait)
    monkeypatch.setattr(
        run, "time", SimpleNamespace(monotonic=lambda: clock.t, time_ns=time.time_ns)
    )
    with TestClient(app) as client:
        manager = client.app_state["runtime"].pose_calibration
        yield client, manager, manager.device


def action(c, **change):
    return c.post(API + "/actions", json={**AUTO, **change})


def test_six_point_zip_and_return_to_configured_home(service):
    c, m, d = service
    d.move = Mock(wraps=d.move)
    d.command_gripper = Mock(wraps=d.command_gripper)
    assert c.get(API + "/state").json()["demo"]
    assert c.get(API + "/preview/wrist").content == b"P4"
    assert c.get(API + "/reference/P3").content == b"P3"
    response = action(c)
    assert response.status_code == 200
    m.join()
    job = c.get(API + "/state").json()["job"]
    assert job["status"] == "completed" and not d.closed
    assert [call.args for call in d.move.call_args_list] == [
        *((TARGETS[name], name) for name in ("P1", "P3", "P2", "P4", "P5", "P6")),
        (CAMDOWN.home_deg, None),
    ]
    assert [x.args for x in d.command_gripper.call_args_list] == [(False,), (True,)]
    assert m.resources.motion_task is None and m.resources.manual_issue() is None
    assert c.get(API + "/history").json() == [job]
    url = API + "/history/" + job["id"]
    assert c.get(url + "/P3/raw").content == b"P3"
    assert c.get(url + "/P7/raw").status_code == 404
    with ZipFile(io.BytesIO(c.get(url + "/download").content)) as z:
        assert len(z.namelist()) == 32
        assert len(z.read("joints_deg.csv").splitlines()) == 43
        assert json.loads(z.read("manifest.json")) == job
        for pose in TARGETS:
            capture = json.loads(z.read(f"poses/{pose}/capture.json"))
            assert capture["error_deg"] == 0 and capture["stable_s"] >= 3
            assert capture["samples"] and capture["wrist"]["mode"] == "MOVE_J"
            assert capture["color"]["simulated"]


@pytest.mark.parametrize(
    "args,expected",
    [
        ({"confirmed": False}, 422),
        ({"revision": "different"}, 409),
        ({"dwell": 0}, 422),
        ({"dwell": 16}, 422),
        ({"dwell": True}, 422),
        ({"targets": [1]}, 422),
        ({"action": "home"}, 409),
        ({"action": "single"}, 422),
    ],
)
def test_reject_invalid_start(service, args, expected):
    c, m, d = service
    assert action(c, **args).status_code == expected
    assert m.job is None and not d.closed


def test_preview_origin_and_other_task(service):
    c, m, d = service
    assert (
        c.post(
            API + "/actions", json=AUTO, headers={"Origin": "http://other"}
        ).status_code
        == 403
    )
    assert c.get(API + "/state?extra=1").status_code == 400
    assert action(c, action="preview_off").status_code == 200
    assert action(c).status_code == 409
    assert action(c, action="preview_on").status_code == 200
    m.resources.calibrating = True
    assert action(c).status_code == 409 and not d.closed


def test_stop_and_separate_home(service):
    c, m, d = service
    entered = Event()
    move = d.move

    def pause(goal, pose):
        move(goal, pose)
        if pose == "P3":
            entered.set()
            m.stop_event.wait(2)

    d.move = pause
    job = action(c).json()["job"]
    assert entered.wait(2)
    assert m.resources.motion_task == job["id"]
    assert action(c).status_code == 409
    assert action(c, action="preview_off").status_code == 409
    assert action(c, action="stop", job_id="wrong").status_code == 409
    assert c.get(API + "/history").json() == []
    with pytest.raises(Conflict):
        m.resources.require_shareable()
    assert action(c, action="stop", job_id=job["id"]).status_code == 200
    m.join()
    assert m.job["status"] == "stopped" and d.closed
    assert d.pose == "P3" and action(c).status_code == 409
    assert [p["pose"] for p in m.job["points"]] == ["P1"]
    d.move = Mock(wraps=move)
    assert action(c, action="home").status_code == 200
    m.join()
    assert m.job["status"] == "completed" and d.closed
    assert [x.args[0] for x in d.move.call_args_list] == [
        CAMDOWN.via_deg,
        CAMDOWN.home_deg,
    ]
    assert len(c.get(API + "/history").json()) == 1


@pytest.mark.parametrize(
    "fault,reason",
    [
        ("angles", "J2 偏差"),
        ("frames", "新帧等待超时"),
        ("disk", "设备或文件操作异常"),
        ("grip", "夹爪动作确认超时"),
    ],
)
def test_failure_no_continuation_or_release(service, fault, reason):
    c, m, d = service
    if fault == "angles":
        d.frames["P1"][2]["joints_deg"][1] += 1.001
    elif fault == "frames":
        d.capture = lambda after: None
    elif fault == "disk":
        m.store.save_point = Mock(side_effect=OSError("disk"))
    else:
        d.command_gripper = lambda opening: False
    assert action(c).status_code == 200
    m.join()
    assert m.job["status"] == "failed" and reason in m.job["message"]
    assert not m.job["points"] and m.resources.manual_issue() is None
    if fault == "grip":
        assert d.pose == "P4"
    else:
        assert d.closed and d.pose == "P1"


def test_continuous_window():
    w = Window([0] * 7)
    for i in range(31):
        elapsed, info = w.add(i / 10, [-1, 1] + [0] * 5)
    assert elapsed == 3 and info["error_deg"] == 1
    assert w.add(3.1, [-1, 1, 0.05] + [0] * 4)[0] > 3
    assert w.add(3.2, [-1, 1, 0.051] + [0] * 4)[0] == 0
    assert w.add(3.3, [-1, 1.01] + [0] * 5)[0] == 0
    assert w.add(3.4, [0] * 7)[0] == 0
    with pytest.raises(RuntimeError, match="150 ms"):
        w.add(3.6, [0] * 7)
    with pytest.raises(RuntimeError, match="反馈"):
        w.add(3.7, [float("nan")] * 7)


def test_empty_gripper_position_uses_closed_count_and_working_width(station):
    config = GripperConfig.model_validate_json(station.path.read_bytes())
    follower = create_follower(config)
    follower.open()
    worker = GripperWorker(follower, config, lambda: None)
    worker.start()
    try:
        for opened, target in [(False, 287), (True, 937)]:
            deadline = time.monotonic() + 1
            while not worker.calibration_position(opened):
                assert time.monotonic() < deadline
                time.sleep(0.002)
            assert worker.sample().state.position == target
    finally:
        worker.disconnect()
    station.sdk.init_effector.assert_not_called()


@pytest.mark.parametrize("manual", [False, True])
def test_hardware_session_only_left(monkeypatch, manual):
    arms, grippers, cameras = Mock(), Mock(), Mock()
    lock = Mock(return_value=nullcontext((Mock(),)))
    monkeypatch.setattr(hardware, "control_session", lock)
    monkeypatch.setattr(hardware, "get_home", lambda: SimpleNamespace(revision="test"))
    grippers.open_follower.return_value = nullcontext(Mock())
    driver = arms.create_driver.return_value
    device = hardware.Hardware(arms, grippers, cameras)
    job = dict(
        home=CAMDOWN.home_deg,
        via=CAMDOWN.via_deg,
        kind="home" if manual else "auto",
        revision="test",
    )
    with device.open(job, Event()) as left:
        assert set(left.control._arms) == {"left"}
        lock.assert_called_once_with(arms.left.config.channel)
        arms.create_driver.assert_called_once_with("left")
        assert driver.validate_target.call_count == (2 if manual else 7)
        assert grippers.open_follower.call_count == (0 if manual else 1)
    driver.close.assert_called_once()


@pytest.mark.parametrize("mode", ["MOVE_J", "MOVE_MIT"])
def test_left_control_replays_poses_in_degrees(monkeypatch, mode):
    """走正式的 50 Hz 轨迹与持位控制。模拟关节跟随前一条 MIT 指令。"""
    from vla_datacenter.runtime.motion import control

    class SimulatedClock:
        now = 1000.0

        def time(self):
            return self.now

        monotonic = time

        def sleep(self, seconds):
            self.now += seconds

    clock = SimulatedClock()
    monkeypatch.setattr(control, "time", clock)
    monkeypatch.setattr(hardware, "time", clock)
    origin = hardware.radians(CAMDOWN.home_deg)
    issued = [origin]

    def feedback(*, allow_unreached_j):
        assert allow_unreached_j
        return SimpleNamespace(
            angles=issued[-1],
            mode_feedback=mode,
            oldest_time=clock.now,
            status_time=clock.now,
            angle_times=(clock.now,) * 4,
        )

    def mit(target, *, check):
        check()
        issued.append(target)

    driver = SimpleNamespace(
        poll=feedback,
        sample=feedback,
        move_mit=mit,
        validate_target=lambda q, margin: None,
    )
    cameras = Mock()
    cameras.frames.return_value = {"wrist": None, "gemini": None}
    gripper = Mock()
    gripper.sample.return_value.state.position = 287
    rig = hardware._Left(driver, gripper, cameras, Event(), lambda: None)
    rig.establish(CAMDOWN.home_deg, False)
    for pose, goal in TARGETS.items():
        rig.move(goal, pose)
        assert rig.hold() == list(goal)
        assert rig.feedback()["mode"] == mode
        assert rig.feedback()["command_deg"] == list(goal)
    rig.move(CAMDOWN.home_deg, None)
    assert rig.hold() == CAMDOWN.home_deg
    assert len(issued) > 1000
    cameras.frames.return_value = {}
    count = len(issued)
    with pytest.raises(RuntimeError, match="相机反馈中断"):
        rig.hold()
    assert len(issued) == count


def test_hardware_requires_two_fresh_frames():
    from vla_datacenter.types.frames import CameraFrame, StreamFrame

    cameras = Mock()
    left = hardware._Left(Mock(), Mock(), cameras, Event(), lambda: None)
    frames = {
        "wrist": CameraFrame(123, (StreamFrame("wrist", "jpeg", b"X"),)),
        "gemini": CameraFrame(
            120,
            (StreamFrame("gemini", "jpeg", b"C"), StreamFrame("depth", "png", b"D")),
        ),
    }
    cameras.frames.return_value = frames
    assert left.capture(121) is None
    assert left.capture(120).wrist_ns == 123
    assert left.capture(120).color_ns == 120
    frames["gemini"] = CameraFrame(130, frames["gemini"].streams[:1])
    with pytest.raises(RuntimeError, match="不完整"):
        left.capture(120)


def test_failed_write_is_not_an_accepted_point(service):
    c, m, d = service
    data = d.frames["P1"][0]
    del data["raw"]
    assert action(c).status_code == 200
    m.join()
    assert m.job["status"] == "failed"
    assert c.get(API + "/history").json()[0]["points"] == []
    assert m.resources.manual_issue() is None
