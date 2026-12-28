"""用现场两版 SDK 和内存 CAN 验证七轴使能、失能及独立回读。"""

import errno
import time

import pytest

from vla_datacenter.drivers.arm import ArmNotReady, create_arm
from vla_datacenter.utils.control_lock import ArmBusy

from .test_nero_virtual import _CHANNEL, _feedback
from .test_nero_virtual import virtual_sdk as virtual_sdk

_ENABLE = bytes.fromhex("08 02 00 00 00 00 00 00")
_DISABLE = bytes.fromhex("08 01 00 00 00 00 00 00")


@pytest.fixture(params=["v111", "v121"])
def connected_arm(virtual_sdk, request):
    _, can, virtual_bus = virtual_sdk
    arm = create_arm(_CHANNEL, firmware=request.param)
    with virtual_bus(channel=_CHANNEL) as peer:
        try:
            arm.open()
            yield arm, peer, can
        finally:
            arm.close()


def _assert_single_frame(peer, payload):
    frame = peer.recv(timeout=0)
    assert frame is not None and frame.arbitration_id == 0x471
    assert not (frame.is_extended_id or frame.is_remote_frame or frame.is_fd)
    assert not frame.is_error_frame and frame.dlc == 8
    assert frame.data == payload
    assert peer.recv(timeout=0) is None


def test_power_sends_once_per_call_without_feedback(connected_arm, monkeypatch):
    arm, peer, _ = connected_arm
    robot = arm._sdk._robot

    def unexpected(*args, **kwargs):
        pytest.fail("使能和失能不应等待或读取控制器反馈")

    monkeypatch.setattr(robot, "get_arm_status", unexpected)
    monkeypatch.setattr(robot, "get_driver_states", unexpected)
    monkeypatch.setattr(robot._ctx, "_wait_for_response", unexpected)

    for command, payload in (
        (arm.disable, _DISABLE),
        (arm.disable, _DISABLE),
        (arm.enable, _ENABLE),
        (arm.enable, _ENABLE),
        (arm.disable, _DISABLE),
    ):
        assert command() is None
        _assert_single_frame(peer, payload)


def _report_enable_bits(connected_arm, enabled):
    arm, peer, can = connected_arm
    for cid, payload in _feedback():
        frame = can.Message(arbitration_id=cid, data=payload, is_extended_id=False)
        if cid == 0x2A1:
            # WEB + MOVE_J 未到位，不应隐式恢复 CAN 或要求运动就绪。
            frame.data[0] = 3
            frame.data[4] = 1
        elif 0x261 <= cid <= 0x267:
            frame.data[5] = 0x40 if enabled[cid - 0x261] else 0
        peer.send(frame)

    # SDK 在后台解析接收帧。等本轮反馈到齐后，验证公开接口保留七轴实际值。
    deadline = time.monotonic() + 1
    while time.monotonic() < deadline:
        state = arm.poll_state()
        if state is not None and state.enabled == enabled:
            break
        time.sleep(0.005)
    actual = arm.read().enabled
    assert actual == enabled
    assert all(type(flag) is bool for flag in actual)


def test_read_reports_actual_joint_enable_bits(connected_arm):
    arm, peer, _ = connected_arm
    _report_enable_bits(connected_arm, (False,) * 7)
    arm.enable()
    _assert_single_frame(peer, _ENABLE)
    assert arm.read().enabled == (False,) * 7  # 尚未收到新反馈
    _report_enable_bits(connected_arm, (True, False, False, True, False, True, True))
    _report_enable_bits(connected_arm, (True,) * 7)

    arm.disable()
    _assert_single_frame(peer, _DISABLE)
    assert arm.read().enabled == (True,) * 7
    _report_enable_bits(connected_arm, (False,) * 7)
    assert peer.recv(timeout=0) is None


def test_power_rejects_disconnected_or_closed_arm(connected_arm, monkeypatch):
    arm, peer, _ = connected_arm
    monkeypatch.setattr(arm._sdk._robot, "is_connected", lambda: False)
    for command in (arm.enable, arm.disable):
        with pytest.raises(ArmNotReady):
            command()
    arm.close()
    for command in (arm.enable, arm.disable):
        with pytest.raises(ArmNotReady):
            command()
    assert peer.recv(timeout=0) is None


@pytest.mark.parametrize("command", ["enable", "disable"])
def test_power_rechecks_lock_before_send(connected_arm, tmp_path, command):
    arm, peer, _ = connected_arm
    (tmp_path / f"{_CHANNEL}.lock").unlink()
    with pytest.raises(ArmBusy):
        getattr(arm, command)()
    assert peer.recv(timeout=0) is None


@pytest.mark.parametrize(
    ("command", "payload", "code"),
    [
        ("enable", _ENABLE, errno.ENOBUFS),
        ("disable", _DISABLE, errno.ENETDOWN),
        ("enable", _ENABLE, errno.EIO),
    ],
)
def test_power_propagates_send_failure_without_retry(
    connected_arm, monkeypatch, command, payload, code
):
    arm, peer, can = connected_arm
    comm = arm._sdk._robot._ctx.get_comm()
    attempted = []

    def fail(msg, timeout=None):
        attempted.append((msg.arbitration_id, bytes(msg.data)))
        raise can.CanOperationError("send failed", error_code=code)

    monkeypatch.setattr(comm.send_bus._bus, "send", fail)
    power = getattr(arm, command)
    with pytest.raises(ArmNotReady):
        power()
    comm.last_error = None  # SDK 收到新反馈可能清空错误，仍应阻止继续发帧。
    with pytest.raises(ArmNotReady):
        power()
    assert attempted == [(0x471, payload)]
    assert peer.recv(timeout=0) is None
