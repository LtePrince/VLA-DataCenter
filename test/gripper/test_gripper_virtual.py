"""仅在受限的内存总线上验证右臂 v111 共享连接的夹爪编解码。"""

import struct
import time
from contextlib import ExitStack

import pytest

from vla_datacenter.drivers.arm.nero import NeroArm

from ..arm.test_nero_virtual import _CHANNEL
from ..arm.test_nero_virtual import virtual_sdk as virtual_sdk


def test_right_gripper_v111_shared_virtual_can(virtual_sdk):
    _, can, virtual_bus = virtual_sdk
    arm = NeroArm(_CHANNEL, firmware="v111")
    with virtual_bus(channel=_CHANNEL) as peer, ExitStack() as devices:
        arm.open()
        devices.callback(arm.close)
        assert type(arm._sdk._robot).__module__.endswith(".v111.driver")
        assert arm._sdk._robot.get_auto_set_motion_mode_enabled() is False

        master = arm.create_master_gripper(lambda: None)
        master.open()
        devices.callback(master.close)
        start = time.time()
        peer.send(
            can.Message(
                arbitration_id=0x2A8,
                data=bytes.fromhex("00 00 dc 76 00 55 40 01"),
                is_extended_id=False,
            )
        )
        master.wait_for_update(start, time.monotonic() + 1)
        state = master.read()
        assert state.angle_deg == pytest.approx(56.438)
        assert state.force_n == pytest.approx(0.085)
        assert state.status == 0x40

        master.spring(63.985, 0.3, ready=lambda: None)
        frame = peer.recv(timeout=0.5)
        assert frame is not None and not frame.is_extended_id
        assert frame.arbitration_id == 0x159
        # 角度模式使能，保持现有零点，不清错、不切换手臂运动模式。
        assert frame.data == struct.pack(">iHBB", 63985, 300, 0x05, 0)
        assert peer.recv(timeout=0.05) is None
        assert arm._sdk._robot.get_auto_set_motion_mode_enabled() is False
