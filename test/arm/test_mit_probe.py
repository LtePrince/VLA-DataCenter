"""显式 MIT 模式诊断的单次发送边界，不连接实机。"""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from vla_datacenter.drivers.arm import ArmNotReady
from vla_datacenter.drivers.arm.nero.diagnostics import ModeReport, _ProbeBus
from vla_datacenter.utils.control_lock import control_lock

from .. import probe_left_mit


def test_probe_requires_explicit_execution(robot):
    assert probe_left_mit.main([]) == 0
    with pytest.raises(SystemExit):
        probe_left_mit.main(["--exec"])
    assert not robot.connected and not robot.reads and not robot.sent


def test_probe_does_not_take_over_busy_arm(robot):
    with control_lock(probe_left_mit.get_arms()["left"].channel):
        assert probe_left_mit.main(["--execute"]) == 3
    assert not robot.connected and not robot.reads and not robot.sent


def test_probe_rejects_unexpected_or_duplicate_frames():
    bus, verify = Mock(), Mock()
    guard = _ProbeBus(bus, verify)
    frame = SimpleNamespace(
        arbitration_id=0x15A,
        data=b"\x01",
        dlc=1,
        is_extended_id=False,
        is_error_frame=False,
        is_remote_frame=False,
        is_fd=False,
    )
    with pytest.raises(ArmNotReady):
        guard.send(frame)
    frame.arbitration_id = 0x4AF
    guard.send(frame)
    with pytest.raises(ArmNotReady):
        guard.send(frame)
    bus.send.assert_called_once()
    verify.assert_called_once()


def test_probe_reports_missing_transient_and_faulted_feedback():
    mit = bytes.fromhex("01 00 06 00 00 00 00 00")
    joint = bytes.fromhex("01 00 01 00 00 00 00 00")
    fault = bytes.fromhex("01 00 06 00 00 00 00 01")

    def result(*frames):
        return ModeReport("MOVE_J", b"", tuple(enumerate(frames, 1))).result

    assert result() == "未收到新的状态帧"
    assert result(mit, joint) == "曾反馈 MOVE_MIT，随后退出"
    assert result(joint, mit, fault) == "控制模式、示教或故障状态异常"
