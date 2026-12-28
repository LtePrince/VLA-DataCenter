"""扳机夹持沿用初始化限矩。"""

import json

import pytest

from .test_gripper_2080 import _GRIP, _GRIP_GOAL, _OPEN, _OPEN_GOAL, _until
from .test_gripper_2080 import station as station


def test_deep_squeeze_keeps_configured_limit(station):
    settings = json.loads(station.path.read_bytes())
    settings["calibration"]["max_torque_pct"] = 15
    station.path.write_text(json.dumps(settings))
    pair = station.connect()
    _until(pair, lambda s: pair.ready)
    station.msg.value = 4.1
    sample = _until(pair, lambda s: s["follower_goal"] == _GRIP_GOAL)
    assert sample["follower_torque_limit"] == 150
    station.msg.value = 56.49
    _until(pair, lambda s: s["follower_count"] == _OPEN_GOAL)
    pair.close()
    limits = [data for data in station.port.writes if data[0] == 48]
    assert limits == [bytes((48, 150, 0))]


@pytest.mark.parametrize("address", [48, 41, 46])
def test_failed_initialization_does_not_open_or_retry(station, address):
    port = station.port
    port.reg[48] = 150
    write = port.write

    def ignore_setting(request):
        before = port.reg[address]
        size = write(request)
        if request[4:6] == bytes((3, address)):
            port.reg[address] = before  # 写应答成功，但回读仍是原值。
        return size

    port.write = ignore_setting
    pair = station.connect()
    with pytest.raises(RuntimeError, match="回读"):
        _until(pair, lambda s: pair.ready)
    assert sum(data[0] == address for data in port.writes) == 1
    assert _OPEN not in port.writes and _GRIP not in port.writes


def test_external_limit_change_interrupts_without_rewriting(station):
    pair = station.connect()
    _until(pair, lambda s: pair.ready)
    station.msg.value = 17
    _until(pair, lambda s: s["follower_goal"] == _GRIP_GOAL)
    station.port.reg[48] = 100
    with pytest.raises(RuntimeError, match="限矩"):
        _until(pair, lambda s: False)
    assert not any(data[0] == 48 for data in station.port.writes)
