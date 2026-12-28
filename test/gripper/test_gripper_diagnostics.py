"""诊断数据与采集快照共用左爪的真实反馈帧。"""

import pytest

from vla_datacenter.runtime.gripper_manager import GripperManager

from .test_gripper_2080 import _OPEN_MM, _until
from .test_gripper_2080 import station as station


@pytest.mark.parametrize(
    "address,value,reason",
    [
        (48, 201, "限矩"),
        (62, 97, "电压"),
        (62, 131, "电压"),
        (31, 17, "零点偏移"),
        (12, 0, "限位"),
        (64, 1, "待执行"),
        (65, 0x20, "故障"),
        (40, 0, "失能"),
    ],
)
def test_live_feedback_fault_reaches_controller(station, address, value, reason):
    pair = station.connect()
    _until(pair, lambda s: pair.ready)
    before = station.port.writes.copy()
    station.port.reg[address] = value
    with pytest.raises(RuntimeError, match=reason):
        _until(pair, lambda s: False)
    assert not pair.ready and not station.port.is_open
    assert station.port.writes == before


def test_temperature_is_sampled_without_controlling_motion(station):
    pair = station.connect()
    _until(pair, lambda s: pair.ready)
    writes = station.port.writes.copy()
    station.port.reg[63] = 60
    sample = _until(pair, lambda s: s["follower_temperature_c"] == 60)
    assert pair.ready and station.port.writes == writes
    manager = GripperManager()
    manager.publish(sample)
    grip = manager.status(shadow="on", homing=False, closed=False)["follower_grip"]
    assert grip == dict(
        width_mm=pytest.approx(_OPEN_MM), load=0, torque_limit=200, phase="following"
    )
