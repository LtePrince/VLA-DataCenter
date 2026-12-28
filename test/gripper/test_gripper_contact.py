"""手柄抓取意图独立于接触、负载和实际停留位置。"""

import struct

import pytest

from .test_gripper_2080 import _CLOSED, _CONTACT, _GRIP, _GRIP_GOAL, _OPEN_GOAL, _until
from .test_gripper_2080 import station as station


@pytest.mark.parametrize(
    "position, load, current",
    [(_GRIP_GOAL, 0, 0), (_CONTACT, 200, 47), (_CLOSED + 339, 85, 21)],
    ids=["empty", "thin", "thick"],
)
def test_grip_intent_does_not_predict_contact(station, position, load, current):
    port = station.port
    write = port.write

    def simulate_object(request):
        size = write(request)
        if request[4] == 3 and request[5:-1] == _GRIP:
            struct.pack_into("<HHH", port.reg, 56, position, 0, load)
            struct.pack_into("<H", port.reg, 69, current)
        return size

    port.write = simulate_object
    pair = station.connect()
    _until(pair, lambda s: pair.ready)
    station.msg.value = 18
    sample = _until(pair, lambda s: s["follower_goal"] == _GRIP_GOAL)
    assert sample["grip_requested"] is True
    assert sample["follower_count"] == position
    assert sample["follower_load"] == load
    assert sample["follower_current_raw"] == current
    assert sample["follower_opening"] == pytest.approx(
        max(0, position - _CLOSED) / (_OPEN_GOAL - _CLOSED)
    )
    assert port.writes.count(_GRIP) == 1


def test_load_without_press_does_not_trigger_grip(station):
    pair = station.connect()
    _until(pair, lambda s: pair.ready)
    station.msg.value = 22
    struct.pack_into("<H", station.port.reg, 60, 0x400 | 85)
    sample = _until(pair, lambda s: s["follower_load"] == 85)
    assert sample["follower_load_reverse"] is True
    assert sample["grip_requested"] is False
    assert _GRIP not in station.port.writes
