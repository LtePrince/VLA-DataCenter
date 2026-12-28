"""校验编解码无需连接控制实例或打开 CAN。"""

import math
import struct
from unittest.mock import Mock

import pytest

from vla_datacenter.utils.protocol.nero_protocol import NeroProtocol


@pytest.mark.parametrize("profile", ["v111", "v112", "v120", "v121"])
def test_angles_in_passive_feedback_match_snapshot_groups(monkeypatch, profile):
    can = pytest.importorskip("can")
    pytest.importorskip("pyAgxArm")
    factory = Mock(side_effect=AssertionError("协议层禁止连接 CAN"))
    monkeypatch.setattr(can, "Bus", factory)
    monkeypatch.setattr(can.interface, "Bus", factory)
    frames = {
        can_id: can.Message(
            arbitration_id=can_id,
            timestamp=1000 + i / 1000,
            data=struct.pack(">ii", (i * 2 + 1) * 1000, (i * 2 + 2) * 1000),
            is_extended_id=False,
        )
        for i, can_id in enumerate((0x2A5, 0x2A6, 0x2A7, 0x2A9))
    }
    feedback = NeroProtocol(profile).decode_feedback(frames)
    snapshot = NeroProtocol(profile)
    groups = [snapshot.decode_angle(frame) for frame in frames.values()]
    assert [g.can_id for g in groups] == list(frames)
    assert [g.payload for g in groups] == [bytes(f.data) for f in frames.values()]
    assert feedback.timestamp == min(g.timestamp_s for g in groups)
    angles = [a for g in groups for a in g.angles]
    assert angles == pytest.approx([math.radians(i) for i in range(1, 8)])
    assert [joint.position_rad for joint in feedback.joints] == angles
    factory.assert_not_called()
