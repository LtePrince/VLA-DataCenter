"""仅用内存 ST3215 串口验证回放开合、末帧和中断。"""

import json
import time
from threading import Event, current_thread
from typing import Literal

import pytest

from vla_datacenter.runtime.gripper import GripperManager, GripperWorker

from .test_gripper_2080 import _DISABLE, _GRIP, _OPEN
from .test_gripper_2080 import station as station


def _until_applied(gripper: GripperWorker, opening: Literal[0, 1]) -> None:
    deadline = time.monotonic() + 1
    while not gripper.set_target(opening):
        if time.monotonic() >= deadline:
            pytest.fail("夹爪动作超时")
        time.sleep(0.005)


def test_enter_only_reads_and_does_not_take_over_right_gripper(station):
    station.port.reg[40] = 1
    with GripperManager().open_follower(lambda: None) as gripper:
        assert station.port.is_open
        with pytest.raises(RuntimeError, match="先完成"):
            gripper.set_target(0)
        for invalid in (True, 2, -1, 0.5):
            with pytest.raises(ValueError, match="0 或 1"):
                gripper.set_target(invalid)
        gripper.wait_for_target()
    assert not station.port.writes and station.port.reg[40]
    station.sdk.init_effector.assert_not_called()


@pytest.mark.parametrize("configured", [True, False])
def test_replay_requires_managed_calibrated_gripper(station, configured, monkeypatch):
    if not configured:
        monkeypatch.delenv("VLA_GRIPPER_CONFIG")
    else:
        port = json.loads(station.path.read_bytes())["port"]
        station.path.write_text(
            json.dumps({"mode": "observe", "port": port, "servo_id": 1})
        )
    with pytest.raises(RuntimeError, match="标定"):
        with GripperManager().open_follower(lambda: None):
            pytest.fail("禁止连接未托管的夹爪")
    assert not station.port.writes


def test_invalid_first_read_never_writes(station):
    station.port.reg[31] = 1
    with pytest.raises(RuntimeError, match="偏移"):
        with GripperManager().open_follower(lambda: None):
            pytest.fail("标定不符")
    assert not station.port.writes


def test_duplicate_frames_and_final_grip_hold_last_target(station):
    port = station.port
    port.reg[48] = 150
    with GripperManager().open_follower(lambda: None) as gripper:
        _until_applied(gripper, 1)
        assert bytes((48, 200, 0)) in port.writes
        for opening in (1, 0, 1):
            _until_applied(gripper, opening)
            for _ in range(10):
                assert gripper.set_target(opening)
        gripper.set_target(0)
        gripper.wait_for_target()
    assert port.writes[-5:] == [_OPEN, _GRIP, _DISABLE, _OPEN, _GRIP]
    assert port.reg[40] and not port.is_open


def test_final_open_does_not_wait_for_physical_arrival(station):
    port = station.port
    with GripperManager().open_follower(lambda: None) as gripper:
        _until_applied(gripper, 1)
        _until_applied(gripper, 0)
        # 张开目标已下发，但始终上报运动中，退出时应直接关闭串口。
        port.reg[66] = 1
        gripper.set_target(1)
        gripper.wait_for_target()
    assert port.writes[-3:] == [_GRIP, _DISABLE, _OPEN]
    assert port.reg[40] and not port.is_open


def test_failed_final_grip_is_reported_without_retry_or_release(station):
    with GripperManager().open_follower(lambda: None) as gripper:
        _until_applied(gripper, 1)
        station.port.reject_grip = True
        with pytest.raises(RuntimeError, match="执行失败"):
            gripper.set_target(0)
            gripper.wait_for_target()
    assert station.port.writes[-2:] == [_OPEN, _GRIP]
    assert station.port.reg[40]


def test_stop_during_worker_check_cancels_pending_grip(station):
    owner = current_thread()
    pending, cancel = Event(), Event()
    opened = False

    def check():
        if opened and current_thread() is not owner:
            pending.set()
            assert cancel.wait(1)
        if cancel.is_set():
            raise RuntimeError("回放停止")

    with GripperManager().open_follower(check) as gripper:
        _until_applied(gripper, 1)
        opened = True
        gripper.set_target(0)
        assert pending.wait(1)
        cancel.set()
        with pytest.raises(RuntimeError, match="回放停止"):
            gripper.set_target(0)
    assert station.port.writes[-1] == _OPEN
    assert station.port.reg[40]


def test_overload_during_initial_open_stops_replay(station):
    station.port.obstruct_open = True
    with GripperManager().open_follower(lambda: None) as gripper:
        with pytest.raises(RuntimeError, match="负载"):
            _until_applied(gripper, 1)
    assert station.port.writes[-2:] == [_OPEN, _DISABLE]


def test_close_error_is_not_mistaken_for_success(station, monkeypatch):
    close = station.port.close

    def fail_close():
        close()
        raise OSError("设备断开")

    with pytest.raises(RuntimeError, match="关闭左夹爪串口失败"):
        with GripperManager().open_follower(lambda: None) as gripper:
            _until_applied(gripper, 1)
            monkeypatch.setattr(station.port, "close", fail_close)
    assert station.port.writes[-1] == _OPEN


def test_stalled_worker_reports_timeout_and_no_late_grip(station):
    owner = current_thread()
    pending, resume = Event(), Event()
    opened = False

    def check():
        if opened and current_thread() is not owner:
            pending.set()
            assert resume.wait(1)

    try:
        with pytest.raises(RuntimeError, match="执行线程未退出"):
            with GripperManager().open_follower(check) as gripper:
                _until_applied(gripper, 1)
                opened = True
                gripper.set_target(0)
                assert pending.wait(1)
                with pytest.raises(RuntimeError, match="未确认左夹爪目标下发"):
                    gripper.wait_for_target()
                time.sleep(0.02)
                with pytest.raises(RuntimeError, match="反馈超时"):
                    gripper.check_feedback()
    finally:
        resume.set()
    assert station.port.writes[-1] == _OPEN
    assert not station.port.is_open
