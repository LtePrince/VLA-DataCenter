"""Exercise Nero's actual CAN codec with an in-memory controller only."""

import errno
import math
import struct
from concurrent.futures import ThreadPoolExecutor
from threading import Event
from unittest.mock import Mock

import pytest

from vla_datacenter.drivers.arm import control

_CHANNEL = "vla_test"
_DEGREES = (5, -10, 15, 20, -25, 30, -35)


def _feedback():
    # Start in MOVE_J. Only switch to MIT after a matching mode command.
    yield 0x2A1, bytes.fromhex("01 00 01 00 00 00 00 00")
    # Joint feedback uses signed big-endian millidegrees.
    angles = [angle * 1000 for angle in _DEGREES] + [0]
    for i, can_id in enumerate((0x2A5, 0x2A6, 0x2A7, 0x2A9)):
        yield can_id, struct.pack(">ii", angles[2 * i], angles[2 * i + 1])
    for can_id in range(0x261, 0x268):
        yield can_id, bytes.fromhex("01 e0 00 19 19 40 00 00")  # enabled


def _controller(
    can,
    peer,
    stop,
    minor,
    accept_mit=True,
    *,
    initial_mode=1,
    web=False,
    enabled=True,
    push=True,
):
    """Refresh all feedback until close, then drain the last cycle of commands."""
    feedback = [
        can.Message(arbitration_id=i, data=payload, is_extended_id=False)
        for i, payload in _feedback()
    ]
    feedback[0].data[2] = initial_mode
    if web:  # 2080 右臂曾经停在 WEB + MOVE_J 未到位。
        feedback[0].data[0] = 3
        feedback[0].data[4] = 1
    if not enabled:
        for driver in feedback[-7:]:
            driver.data[5] = 0
    version = can.Message(
        arbitration_id=0x4AF,
        data=bytes([0, 0, 0, 0, 0, 0, 1, minor]),
        is_extended_id=False,
    )
    commands = []
    while True:
        done = stop.is_set()
        while (msg := peer.recv(timeout=0)) is not None:
            if msg.arbitration_id == 0x4AF:
                peer.send(version)
            elif msg.arbitration_id == 0x151 and msg.data[6] == 1:
                push = True
                feedback[0].data[0] = 1
            elif msg.arbitration_id == 0x471 and msg.data[:2] == bytes([8, 2]):
                for driver in feedback[-7:]:
                    driver.data[5] = 0x40
            elif (
                accept_mit
                and msg.arbitration_id == 0x151
                and msg.data[:2] == b"\x01\x06"
                and msg.data[3] == 0xAD
            ):
                feedback[0].data[0] = 1
                feedback[0].data[2] = 0x06
            commands.append((msg.arbitration_id, bytes(msg.data)))
        if done:
            return commands
        if push:
            for frame in feedback:
                peer.send(frame)
        stop.wait(0.01)


@pytest.fixture
def virtual_sdk(monkeypatch, tmp_path):
    can = pytest.importorskip("can")
    from can.interfaces.virtual import VirtualBus

    def virtual_bus(*, interface, channel, **kwargs):
        if interface != "virtual" or channel != _CHANNEL:
            pytest.fail("The integration test permits only the private virtual bus")
        return VirtualBus(channel=channel, **kwargs)

    monkeypatch.setenv("STELLAR_LOCK_DIR", str(tmp_path))
    monkeypatch.setattr(control, "_PROC", tmp_path)
    monkeypatch.setattr(can, "Bus", virtual_bus)
    monkeypatch.setattr(can.interface, "Bus", virtual_bus)

    sdk = pytest.importorskip("pyAgxArm")
    original_config = sdk.create_agx_arm_config

    def virtual_config(*args, **kwargs):
        kwargs["interface"] = "virtual"
        return original_config(*args, **kwargs)

    monkeypatch.setattr(sdk, "create_agx_arm_config", virtual_config)
    return sdk, can, VirtualBus


@pytest.mark.parametrize("code", [errno.ENOBUFS, errno.ENETDOWN])
def test_sdk_cannot_hide_send_failure(virtual_sdk, monkeypatch, code):
    from vla_datacenter.drivers.arm.nero import ArmNotReady, NeroArm

    _, can, virtual_bus = virtual_sdk
    attempted = []

    def fail_once(self, msg, timeout=None):
        attempted.append(msg.arbitration_id)
        if len(attempted) == 1:
            raise can.CanOperationError("send failed", error_code=code)

    monkeypatch.setattr(virtual_bus, "send", fail_once)
    arm = NeroArm(_CHANNEL, firmware="v121")
    try:
        arm.open()
        comm = arm._robot._ctx.get_comm()
        frame = can.Message(arbitration_id=0x4AF, is_extended_id=False)
        comm.send(frame)  # SDK 将这两类错误视为可恢复。
        comm.last_error = None  # 收到下一帧时 SDK 会清空错误。
        with pytest.raises(ArmNotReady, match="丢帧"):
            arm.poll()
        with pytest.raises(ArmNotReady, match="丢帧"):
            comm.send(frame)
        assert attempted == [0x4AF]
    finally:
        arm.close()


@pytest.mark.parametrize(
    ("minor", "profile"), [(11, "v111"), (12, "v112"), (20, "v120"), (23, "v121")]
)
def test_hold_current_nero_virtual_can(virtual_sdk, minor, profile):
    from vla_datacenter.drivers.arm.nero import NeroArm

    sdk, can, VirtualBus = virtual_sdk
    arm = NeroArm(_CHANNEL, firmware=profile)
    stop = Event()
    with VirtualBus(channel=_CHANNEL) as peer, ThreadPoolExecutor(1) as pool:
        controller = pool.submit(_controller, can, peer, stop, minor, initial_mode=6)
        try:
            arm.open()
            assert type(arm._robot).__module__.endswith(f".{profile}.driver")
            assert (
                sdk.resolve_firmware_profile(sdk.ArmModel.NERO, f"1.{minor}") == profile
            )
            target = arm.hold_current(duration_s=0.2)
        finally:
            stop.set()
            arm.close()
        commands = controller.result()

    assert commands[0][0] == 0x4AF  # Firmware request precedes any motion command.
    expected = tuple(math.radians(angle) for angle in _DEGREES)
    assert target == pytest.approx(expected)
    modes = [data for cid, data in commands if cid == 0x151]
    assert modes == []
    holds = [(cid, data) for cid, data in commands if cid not in (0x151, 0x4AF)]
    assert len(holds) >= 14
    assert [cid for cid, _ in holds] == list(range(0x15A, 0x161)) * (len(holds) // 7)
    for cid, payload in holds:
        # 16-bit position reference over [-12.5, 12.5] rad, truncated by the SDK.
        ref = int.from_bytes(payload[:2], "big") * 25 / 65535 - 12.5
        assert ref == pytest.approx(expected[cid - 0x15A], abs=25 / 65535)
        # Four 12-bit fields for v_des=0, kp=10, kd=0.8 and t_ff=0.
        assert payload[2:] == bytes.fromhex("7f f0 51 94 77 ff")


@pytest.mark.parametrize("accept_mit", [False, True])
def test_explicit_left_mit_only_sends_one_mode_request(
    virtual_sdk, monkeypatch, capsys, accept_mit
):
    from vla_datacenter.configs import ArmConfig
    from vla_datacenter.runtime import arm

    from .. import probe_left_mit

    sdk, can, virtual_bus = virtual_sdk
    cfg = ArmConfig(_CHANNEL, "1.23")
    monkeypatch.setattr(arm, "get_arms", lambda: {"left": cfg})
    monkeypatch.setattr(probe_left_mit, "get_arms", arm.get_arms)
    check = Mock(wraps=control.check_old_controllers)
    monkeypatch.setattr(control, "check_old_controllers", check)
    driver = sdk.AgxArmFactory.load_class(
        sdk.create_agx_arm_config(robot="nero", firmeware_version="v121")
    )
    original = driver.set_motion_mode
    calls = []

    def explicit(robot, mode):
        calls.append((mode, robot.get_auto_set_motion_mode_enabled()))
        original(robot, mode)

    monkeypatch.setattr(driver, "set_motion_mode", explicit)
    stop = Event()
    with virtual_bus(channel=_CHANNEL) as peer, ThreadPoolExecutor(1) as pool:
        controller = pool.submit(_controller, can, peer, stop, 23, accept_mit)
        try:
            code = probe_left_mit.main(["--execute"])
        finally:
            stop.set()
        check.assert_called_once()
        assert controller.result() == [
            (0x4AF, b"\x01"),
            (0x151, bytes.fromhex("01 06 32 ad 00 00 00 00")),
        ]
    output = capsys.readouterr().out
    assert calls == [("mit", False)]
    assert "RX 0x2A1" in output
    assert ("收到 MOVE_MIT" if accept_mit else "持续反馈 MOVE_J") in output
    assert code == (0 if accept_mit else 1)
    assert control.observe_control_lock(_CHANNEL) == (False, None)


@pytest.mark.parametrize(
    "minor,web,enabled,push,mode",
    [
        (11, True, True, True, 1),
        (11, False, False, False, 1),
        (23, True, False, True, 1),
        (23, False, True, True, 6),
    ],
)
def test_initialize_real_sdk_virtual_can(virtual_sdk, minor, web, enabled, push, mode):
    from vla_datacenter.drivers.arm.nero import NeroArm

    _, can, virtual_bus = virtual_sdk
    arm = NeroArm(_CHANNEL, firmware="v111" if minor == 11 else "v121")
    stop = Event()
    with virtual_bus(channel=_CHANNEL) as peer, ThreadPoolExecutor(1) as pool:
        controller = pool.submit(
            _controller,
            can,
            peer,
            stop,
            minor,
            web=web,
            enabled=enabled,
            push=push,
            initial_mode=mode,
        )
        try:
            arm.open(manual_mode=False)
            arm.initialize(f"1.{minor}")
        finally:
            stop.set()
            arm.close()
        commands = controller.result()

    expected = []
    if not push:
        expected += [
            (0x470, bytes(8)),
            (0x151, bytes.fromhex("01 ff 32 00 00 00 01 00")),
        ]
    expected += [(0x4AF, b"\x01"), (0x475, bytes.fromhex("08 00 00 01 f4 ae 00 00"))]
    if not enabled:
        expected.append((0x471, bytes.fromhex("08 02 00 00 00 00 00 00")))
    if mode != 6 or web:
        expected.append((0x151, bytes.fromhex("01 06 32 ad 00 00 00 00")))
    assert commands[: len(expected)] == expected
    holds = commands[len(expected) :]
    assert 35 * 7 <= len(holds) <= 51 * 7
    assert [cid for cid, _ in holds] == list(range(0x15A, 0x161)) * (len(holds) // 7)
    for cid, payload in holds:
        ref = int.from_bytes(payload[:2], "big") * 25 / 65535 - 12.5
        assert ref == pytest.approx(math.radians(_DEGREES[cid - 0x15A]), abs=25 / 65535)
        assert payload[2:] == bytes.fromhex("7f f0 51 94 77 ff")
    assert control.observe_control_lock(_CHANNEL) == (False, None)


def _mode_controller(can, peer, stop, minor, states, *, switch_on=0x151, j5_speed=0):
    """Advance the simulated 0x2A1 on a mode request or the last target frame."""
    feedback = [
        can.Message(arbitration_id=i, data=payload, is_extended_id=False)
        for i, payload in _feedback()
    ]
    for i, angle in enumerate(_DEGREES):
        feedback.append(
            can.Message(
                arbitration_id=0x251 + i,
                data=struct.pack(
                    ">hhi",
                    j5_speed if i == 4 else 0,
                    0,
                    round(math.radians(angle) * 1000),
                ),
                is_extended_id=False,
            )
        )
    version = can.Message(
        arbitration_id=0x4AF,
        data=bytes(6) + bytes((1, minor)),
        is_extended_id=False,
    )
    statuses = iter(bytes.fromhex(state) for state in states)
    feedback[0].data[:] = next(statuses)
    commands = []
    while True:
        done = stop.is_set()
        while (msg := peer.recv(timeout=0)) is not None:
            commands.append((msg.arbitration_id, bytes(msg.data)))
            if msg.arbitration_id == 0x4AF:
                peer.send(version)
            elif msg.arbitration_id == switch_on:
                feedback[0].data[:] = next(statuses, feedback[0].data)
        if done:
            return commands
        for frame in feedback:
            peer.send(frame)
        stop.wait(0.01)


_MODE_FRAMES = {
    # 预期的 0x151 和模拟的 0x2A1，独立于被测 SDK 编码。
    "can-j": ("01010a0000000000", "0100010000000000"),
    "can-mit": ("01060aad00000000", "0100060001000000"),
    "web-j": ("03010a0000000000", "0300010000000000"),
    "web-mit": ("03060aad00000000", "0300060001000000"),
}


@pytest.mark.parametrize("speed", [-137, -51, -50, 49, 50, 51])
def test_mode_probe_speed_threshold(virtual_sdk, speed):
    from vla_datacenter.drivers.arm import ArmNotReady, sdk_mode_probe

    _, can, virtual_bus = virtual_sdk
    arm = sdk_mode_probe.NeroModeProbe(_CHANNEL, firmware="v121")
    stop = Event()
    with virtual_bus(channel=_CHANNEL) as peer, ThreadPoolExecutor(1) as pool:
        controller = pool.submit(
            _mode_controller,
            can,
            peer,
            stop,
            23,
            [_MODE_FRAMES["can-j"][1]],
            j5_speed=speed,
        )
        try:
            arm.open(manual_mode=False)
            arm.prepare("1.23")
            if abs(speed) <= 50:
                assert arm.stationary() == "can-j"
            else:
                with pytest.raises(ArmNotReady, match="J5 未静止"):
                    arm.transition("can-j", "can-mit", 10, j1_mit="direct")
        finally:
            stop.set()
            arm.close()
        assert controller.result() == [(0x4AF, b"\x01")]


@pytest.mark.parametrize(
    "minor,initial,targets,ignored",
    [
        (23, "can-mit", None, False),
        (11, "can-mit", ["web-mit", "can-mit", "can-j"], False),
        (23, "can-j", ["can-mit"], True),
    ],
)
def test_sdk_mode_probe_only_sends_requested_modes(
    virtual_sdk, monkeypatch, minor, initial, targets, ignored
):
    from vla_datacenter.drivers.arm import sdk_mode_probe

    _, can, virtual_bus = virtual_sdk
    monkeypatch.setattr(sdk_mode_probe, "_WINDOW", 0.24)
    monkeypatch.setattr(sdk_mode_probe, "_STILL_TIME", 0.05)
    profile = "v111" if minor == 11 else "v121"
    arm = sdk_mode_probe.NeroModeProbe(_CHANNEL, firmware=profile)
    from .probe_sdk_modes import plan

    if targets is None:
        targets = [target for _, target in plan(initial, basic=False)]
    steps = []
    for target in targets:
        actual = initial if ignored else target
        tx, rx = _MODE_FRAMES[target][0], _MODE_FRAMES[actual][1]
        if minor == 11 and actual == "can-j":
            rx = "0100010001000000"  # 模式已切换，但目标未到位。
        steps.append((target, tx, rx, actual))
    states = [_MODE_FRAMES[initial][1], *(rx for _, _, rx, _ in steps)]
    stop = Event()
    with virtual_bus(channel=_CHANNEL) as peer, ThreadPoolExecutor(1) as pool:
        controller = pool.submit(_mode_controller, can, peer, stop, minor, states)
        try:
            arm.open(manual_mode=False)
            arm.prepare(f"1.{minor}")
            assert arm.stationary() == initial
            switch = Mock(wraps=arm._robot.set_motion_mode)
            monkeypatch.setattr(arm._robot, "set_motion_mode", switch)
            before = initial
            for target, tx, rx, actual in steps:
                report = arm.transition(before, target, 10)
                switch.assert_called_once_with(target.split("-")[1])
                switch.reset_mock()
                assert report["tx"] == tx
                assert report["frames"]
                assert report["actual"] == actual
                assert report["arrived"] == (bytes.fromhex(rx)[4] == 0)
                expected = "matched" if actual == target else "unchanged"
                assert report["result"] == expected
                before = actual
        finally:
            stop.set()
            arm.close()
        assert controller.result() == [(0x4AF, b"\x01")] + [
            (0x151, bytes.fromhex(tx)) for _, tx, _, _ in steps
        ]
    assert control.observe_control_lock(_CHANNEL) == (False, None)


@pytest.mark.parametrize(
    "before,target,corrupt",
    [
        ("can-mit", "can-j", False),
        ("can-j", "can-mit", False),
        ("can-mit", "can-j", True),
    ],
)
def test_sdk_mode_probe_holds_measured_pose_once(
    virtual_sdk, monkeypatch, before, target, corrupt
):
    from vla_datacenter.drivers.arm import sdk_mode_probe

    _, can, virtual_bus = virtual_sdk
    monkeypatch.setattr(sdk_mode_probe, "_WINDOW", 0.24)
    monkeypatch.setattr(sdk_mode_probe, "_STILL_TIME", 0.05)
    arm = sdk_mode_probe.NeroModeProbe(_CHANNEL, firmware="v121")
    states = [_MODE_FRAMES[before][1], _MODE_FRAMES[target][1]]
    if target == "can-j":
        # J targets use the same signed millidegrees as the four feedback frames.
        angles = [
            data for cid, data in _feedback() if cid in (0x2A5, 0x2A6, 0x2A7, 0x2A9)
        ]
        holds = list(zip((0x155, 0x156, 0x157, 0x170), angles, strict=True))
    else:
        # MIT position followed by zero velocity, kp=10, kd=0.8 and zero torque.
        holds = []
        for i, angle in enumerate(_DEGREES):
            pos = int((math.radians(angle) + 12.5) * 65535 / 25)
            holds.append(
                (0x15A + i, struct.pack(">H", pos) + bytes.fromhex("7ff0519477ff"))
            )

    stop = Event()
    with virtual_bus(channel=_CHANNEL) as peer, ThreadPoolExecutor(1) as pool:
        controller = pool.submit(
            _mode_controller, can, peer, stop, 23, states, switch_on=holds[-1][0]
        )
        try:
            arm.open(manual_mode=False)
            arm.prepare("1.23")
            if corrupt:
                move_j = arm._robot.move_j
                monkeypatch.setattr(
                    arm._robot, "move_j", lambda joints: move_j([0.0] * 7)
                )
                with pytest.raises(RuntimeError, match="拒绝意外或重复的 CAN 报文"):
                    arm.transition(before, target, 10, hold_once=True)
                assert arm.partial_report["hold_tx"] == []
            else:
                report = arm.transition(before, target, 10, hold_once=True)
                assert report["result"] == "matched"
                assert [
                    (int(f["id"], 16), bytes.fromhex(f["data"]))
                    for f in report["hold_tx"]
                ] == holds
                assert report["max_drift_deg"] == pytest.approx(0)
        finally:
            stop.set()
            arm.close()
        assert controller.result() == [
            (0x4AF, b"\x01"),
            (0x151, bytes.fromhex(_MODE_FRAMES[target][0])),
            *([] if corrupt else holds),
        ]
    assert control.observe_control_lock(_CHANNEL) == (False, None)


@pytest.mark.parametrize(
    "source,variant,outcome",
    [
        ("can", "direct", "can-mit"),
        ("can", "direct", "can-j"),
        ("can", "explicit", "can-mit"),
        ("can", "explicit", "can-j"),
        ("can", "auto", "can-mit"),
        ("can", "auto", "can-j"),
        ("can", "auto", "missing-mode-frame"),
        ("can", "direct", "unexpected-mode-frame"),
        ("web", "direct", "web-mit"),
        ("web", "direct", "web-j"),
        ("web", "direct", "can-mit"),
        ("web", "direct", "unexpected-mode-frame"),
    ],
)
def test_sdk_j1_mit_probe(virtual_sdk, monkeypatch, source, variant, outcome):
    from vla_datacenter.drivers.arm import sdk_mode_probe

    _, can, virtual_bus = virtual_sdk
    monkeypatch.setattr(sdk_mode_probe, "_WINDOW", 0.24)
    monkeypatch.setattr(sdk_mode_probe, "_STILL_TIME", 0.05)
    arm = sdk_mode_probe.NeroModeProbe(_CHANNEL, firmware="v121")
    pos = int((math.radians(_DEGREES[0]) + 12.5) * 65535 / 25)
    j1 = struct.pack(">H", pos) + bytes.fromhex("7ff0519477ff")
    mode_tx = _MODE_FRAMES["can-mit"][0] if variant != "direct" else None
    expected = [(0x4AF, b"\x01")]
    before, target = f"{source}-j", f"{source}-mit"
    states = [_MODE_FRAMES[before][1]]
    if outcome not in ("unexpected-mode-frame", "missing-mode-frame"):
        states.append(_MODE_FRAMES[outcome][1])
        if mode_tx:
            expected.append((0x151, bytes.fromhex(mode_tx)))
        expected.append((0x15A, j1))

    stop = Event()
    with virtual_bus(channel=_CHANNEL) as peer, ThreadPoolExecutor(1) as pool:
        controller = pool.submit(
            _mode_controller, can, peer, stop, 23, states, switch_on=0x15A
        )
        try:
            arm.open(manual_mode=False)
            arm.prepare("1.23")
            assert arm._robot.get_auto_set_motion_mode_enabled() is False
            if source == "web":
                for invalid in ("explicit", "auto"):
                    with pytest.raises(ValueError, match="WEB 只允许直发"):
                        arm.transition(before, target, 10, j1_mit=invalid)
            switch = Mock(wraps=arm._robot.set_motion_mode)
            monkeypatch.setattr(arm._robot, "set_motion_mode", switch)
            if outcome == "missing-mode-frame":
                # 自动组缺少模式帧时不得把目标直接放行，也不能自行补发。
                monkeypatch.setattr(arm._robot, "_maybe_set_motion_mode", Mock())
                with pytest.raises(RuntimeError, match="拒绝意外或重复的 CAN 报文"):
                    arm.transition(before, target, 10, j1_mit="auto")
                switch.assert_not_called()
                assert arm.partial_report["hold_tx"] == []
            elif outcome == "unexpected-mode-frame":
                # 模拟 SDK 无视自动切换开关，在 move_mit 内先尝试发送 0x151。
                monkeypatch.setattr(arm._robot, "_maybe_set_motion_mode", switch)
                with pytest.raises(RuntimeError, match="拒绝意外或重复的 CAN 报文"):
                    arm.transition(before, target, 10, j1_mit="direct")
                switch.assert_called_once_with("mit")
            else:
                report = arm.transition(before, target, 10, j1_mit=variant)
                assert report["auto_set_motion_mode_enabled"] is (variant == "auto")
                if mode_tx:
                    switch.assert_called_once_with("mit")
                else:
                    switch.assert_not_called()
                assert report["tx"] == mode_tx
                (sent,) = report["hold_tx"]
                assert int(sent["id"], 16) == 0x15A
                assert sent["data"] == j1.hex()
                assert report["actual"] == outcome
                assert report["result"] == {target: "matched", before: "unchanged"}.get(
                    outcome, "partial"
                )
                frames = report["frames"]
                assert 0 < frames[0][0] <= 50
                assert 190 <= frames[-1][0] <= 240
                assert frames[-1][1] == states[-1]
            assert arm._robot.get_auto_set_motion_mode_enabled() is False
        finally:
            stop.set()
            arm.close()
        assert controller.result() == expected
    assert control.observe_control_lock(_CHANNEL) == (False, None)
