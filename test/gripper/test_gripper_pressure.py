"""持续按住只回读，不追加加压指令或重复闭合。"""

from .test_gripper_2080 import _DISABLE, _GRIP, _OPEN, _OPEN_GOAL, _until
from .test_gripper_2080 import station as station


def test_each_squeeze_writes_one_grip_and_one_release(station):
    pair = station.connect()
    _until(pair, lambda s: pair.ready)
    writes = station.port.writes
    start = len(writes)
    for angle in (19.5, 11.2, 4.1):
        station.msg.value = angle
        _until(pair, lambda s: s["follower_load"] == 200)
        # 夹持期间失载、重新带载均不应触发补抓。
        for load in (0, 80, 200):
            station.port.reg[60] = load
            sample = _until(pair, lambda s: s["follower_load"] == load)
            assert sample["grip_requested"] is True
            assert sample["follower_torque_limit"] == 200
        station.msg.value = 30
        _until(pair, lambda s: s["follower_count"] == _OPEN_GOAL)
    assert writes[start:] == [_GRIP, _DISABLE, _OPEN] * 3
