"""单独通过 ArmManager 切换模式，真实 SDK 编解码，CAN 收发仅在内存中。"""

from contextlib import contextmanager
from types import SimpleNamespace

import pytest

from vla_datacenter.configs import ArmConfig
from vla_datacenter.drivers.arm import ArmNotReady
from vla_datacenter.drivers.arm.nero import feedback, mode
from vla_datacenter.runtime import resources
from vla_datacenter.runtime.arm import ArmManager, ModeChange, readiness
from vla_datacenter.runtime.arm import feedback as joints
from vla_datacenter.runtime.arm import mode as arm_mode
from vla_datacenter.utils import control_lock as control

_MODES = {
    "can-j": ("CAN_CTRL", "MOVE_J", 1, 1),
    "can-mit": ("CAN_CTRL", "MOVE_MIT", 1, 6),
    "web-j": ("ETHERNET_CONTROL_MODE", "MOVE_J", 3, 1),
    "web-mit": ("ETHERNET_CONTROL_MODE", "MOVE_MIT", 3, 6),
}


def _command(before, after):
    return ModeChange(
        expected_control_mode=_MODES[before][0],
        expected_mode_feedback=_MODES[before][1],
        control_mode=_MODES[after][0],
        mode_feedback=_MODES[after][1],
        speed_percent=37,
        confirmed=True,
    )


def _status(source, motion):
    # MOVE_J 已到位，MOVE_MIT 不要求到位。
    return bytes((source, 0, motion, 0, int(motion == 6), 0, 0, 0))


def _snapshot(source, motion):
    yield 0x2A1, _status(source, motion)
    for identifier in (0x2A5, 0x2A6, 0x2A7, 0x2A9):
        yield identifier, bytes(8)
    for joint in range(1, 8):
        yield 0x250 + joint, bytes(8)
        yield 0x260 + joint, bytes.fromhex("01 e0 00 19 19 40 00 00")


@pytest.fixture(params=["left", "right"])
def rig(request, robot, monkeypatch):
    can = pytest.importorskip("can")
    pytest.importorskip("pyAgxArm")
    configs = {
        "left": ArmConfig("sim_left", "1.23"),
        "right": ArmConfig("sim_right", "1.11"),
    }
    monkeypatch.setattr(resources, "get_arms", lambda: configs)
    clock = robot.clock
    for module in (feedback, mode, joints, readiness, arm_mode):
        monkeypatch.setattr(module, "time", clock)
    side = request.param
    config = configs[side]
    minor = int(config.firmware_version.split(".")[1])
    device = SimpleNamespace(state=(3, 1), fault=None, sent=[])

    @contextmanager
    def bus(*, channel, **kwargs):
        assert channel == config.channel
        frames = _snapshot(*device.state)
        pending = None

        def send(frame, timeout):
            nonlocal pending
            pending = frame.arbitration_id
            device.sent.append((pending, bytes(frame.data)))
            if pending == 0x4AF and device.fault == "changed":
                device.state = (1, 1)
            if pending == 0x151 and device.fault != "ignored":
                device.state = tuple(frame.data[:2])

        def recv(timeout):
            if pending == 0x4AF:
                identifier, payload = 0x4AF, bytes(6) + bytes((1, minor))
            elif pending == 0x151:
                identifier, payload = 0x2A1, _status(*device.state)
            else:
                sample = next(frames, None)
                if sample is None:
                    return None
                identifier, payload = sample
            clock.sleep(min(timeout, 0.010 if pending else 0.0001))
            return can.Message(
                arbitration_id=identifier,
                data=payload,
                timestamp=clock.time(),
                is_extended_id=False,
            )

        yield SimpleNamespace(send=send, recv=recv)

    monkeypatch.setattr(can, "Bus", bus)
    monkeypatch.setattr(can.interface, "Bus", bus)
    manager = ArmManager(resources.ResourceManager())
    yield manager, side, device
    with manager.resources.manual_arm(), control.control_lock(config.channel):
        pass


@pytest.mark.parametrize("after", _MODES)
@pytest.mark.parametrize("before", _MODES)
def test_manager_switch_mode(rig, before, after):
    manager, side, device = rig
    device.state = _MODES[before][2:]
    command = _command(before, after)
    if before == after:
        with pytest.raises(ArmNotReady, match="均未改变"):
            manager.switch_mode(side, command)
        assert not device.sent
    else:
        manager.switch_mode(side, command)
        source, motion = _MODES[after][2:]
        flag = 0xAD if motion == 6 else 0
        assert device.sent == [
            (0x4AF, b"\x01"),
            (0x151, bytes((source, motion, 37, flag, 0, 0, 0, 0))),
        ]
    actual = manager.read_joints(side)
    assert (actual.control_mode, actual.mode_feedback) == _MODES[after][:2]


@pytest.mark.parametrize(
    "fault,reason,expected",
    [
        ("changed", "当前模式已变化", [0x4AF]),
        ("ignored", "未收到持续匹配", [0x4AF, 0x151]),
    ],
)
def test_manager_aborts_without_retry(rig, fault, reason, expected):
    manager, side, device = rig
    device.fault = fault
    with pytest.raises(ArmNotReady, match=reason):
        manager.switch_mode(side, _command("web-j", "can-mit"))
    assert [identifier for identifier, _ in device.sent] == expected
