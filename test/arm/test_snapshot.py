"""为快照采样提供只接收的内存总线，角度仍由两个固件版本的 SDK 解析。"""

import math
import struct
from queue import Empty, Queue
from threading import Event
from unittest.mock import Mock

import pytest

from vla_datacenter.configs import ArmConfig
from vla_datacenter.drivers.arm.feedback import FeedbackUnavailable
from vla_datacenter.drivers.arm.snapshot import angle_capture

can = pytest.importorskip("can")
_CONFIGS = {"left": ArmConfig("can_l", "1.23"), "right": ArmConfig("can_r", "1.11")}
_IDS = (0x2A5, 0x2A6, 0x2A7, 0x2A9)
_IMAGE = 1_700_000_000


class _Bus:
    def __init__(self):
        self.frames = Queue()
        self.listening = Event()
        self.closed = False

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.closed = True

    def emit(self, can_id, offset_ms, degree=1, **flags):
        payload = struct.pack(">ii", degree * 1000, -degree * 1000)
        self.frames.put(
            can.Message(
                arbitration_id=can_id,
                timestamp=_IMAGE + offset_ms / 1000,
                data=payload,
                is_extended_id=False,
                **flags,
            )
        )

    def recv(self, timeout):
        self.listening.set()
        try:
            frame = self.frames.get(timeout=timeout)
        except Empty:
            return None
        if isinstance(frame, Exception):
            raise frame
        return frame


@pytest.fixture
def buses(monkeypatch):
    pytest.importorskip("pyAgxArm")
    left, right = _Bus(), _Bus()
    factory = Mock(side_effect=[left, right])
    monkeypatch.setattr(can, "Bus", factory)
    monkeypatch.setattr(can.interface, "Bus", factory)
    return left, right


def test_nearest_per_group_before_and_after_image(buses):
    left, right = buses
    with angle_capture(_CONFIGS) as capture:
        assert left.listening.wait(1) and right.listening.wait(1)
        assert [call.kwargs["channel"] for call in can.Bus.call_args_list] == [
            "can_l",
            "can_r",
        ]
        for key in _IDS:
            left.emit(key, -20, 90)
        for i, key in enumerate(_IDS):
            left.emit(key, i - 4, i + 1)
            right.emit(key, -1, 40 + i)
        left.emit(0x2A5, 0, is_rx=False)
        left.emit(0x2A6, 0, dlc=4)
        left.emit(0x2A7, 0, is_fd=True)
        for i, key in enumerate(_IDS):
            left.emit(key, i + 1, i + 11)
            right.emit(key, 10, 80)
        samples = capture.nearest(_IMAGE * 10**9)
    assert left.closed and right.closed
    groups = samples["left"]
    assert tuple(group.can_id for group in groups) == _IDS
    assert [g.group for g in groups] == ["joint_12", "joint_34", "joint_56", "joint_7"]
    assert [g.timestamp_s for g in groups] == [
        _IMAGE + ms / 1000 for ms in (1, 2, -2, -1)
    ]
    assert [g.payload for g in groups] == [
        struct.pack(">ii", d * 1000, -d * 1000) for d in (11, 12, 3, 4)
    ]
    for side, degrees in (
        ("left", [11, -11, 12, -12, 3, -3, 4]),
        ("right", [40, -40, 41, -41, 42, -42, 43]),
    ):
        assert [a for g in samples[side] for a in g.angles] == pytest.approx(
            [math.radians(d) for d in degrees]
        )


def test_accept_single_candidate_at_window_edges(buses):
    left, right = buses
    with angle_capture(_CONFIGS) as capture:
        for key in _IDS:
            left.emit(key, -150)
            right.emit(key, 150)
        samples = capture.nearest(_IMAGE * 10**9)
    assert all(g.timestamp_s == _IMAGE - 0.15 for g in samples["left"])
    assert all(g.timestamp_s == _IMAGE + 0.15 for g in samples["right"])


@pytest.mark.parametrize("outside", [False, True])
def test_missing_or_out_of_window_group_fails_both_arms(buses, outside):
    left, right = buses
    with pytest.raises(FeedbackUnavailable, match="右臂.*joint_7"):
        with angle_capture(_CONFIGS) as capture:
            for key in _IDS:
                left.emit(key, 0)
                if key != 0x2A9:
                    right.emit(key, 0)
            if outside:
                right.emit(0x2A9, -151)
                right.emit(0x2A9, 151)
            capture.nearest(_IMAGE * 10**9)
    assert left.closed and right.closed


def test_disconnect_during_receive_releases_both_buses(buses):
    left, right = buses
    with pytest.raises(FeedbackUnavailable, match="右臂.*断线"):
        with angle_capture(_CONFIGS) as capture:
            right.frames.put(can.CanError("断线"))
            capture.nearest(_IMAGE * 10**9)
    assert left.closed and right.closed


def test_second_bus_unavailable_releases_first(buses):
    left, _ = buses
    can.Bus.side_effect = [left, OSError("网卡不可用")]
    with pytest.raises(FeedbackUnavailable, match="网卡不可用"):
        with angle_capture(_CONFIGS):
            pytest.fail("双臂未就绪")
    assert left.closed


def test_camera_error_releases_buses_and_propagates(buses):
    with pytest.raises(TimeoutError, match="相机"):
        with angle_capture(_CONFIGS):
            raise TimeoutError("相机超时")
    assert all(bus.closed for bus in buses)
