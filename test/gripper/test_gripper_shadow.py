"""影子模式的配置、双设备连接及右手柄反馈。"""

import json
import time

import pytest

from vla_datacenter.runtime.gripper.pair import create_gripper_pair

from .test_gripper_2080 import _GRIP, _GRIP_GOAL, _until
from .test_gripper_2080 import station as station


def test_unconfigured_and_invalid_port_do_not_connect(station, monkeypatch):
    monkeypatch.delenv("VLA_GRIPPER_CONFIG")
    assert create_gripper_pair(None, None) is None
    config = json.loads(station.path.read_bytes())
    config["port"] = "/dev/ttyACM0"
    station.path.write_text(json.dumps(config))
    monkeypatch.setenv("VLA_GRIPPER_CONFIG", str(station.path))
    with pytest.raises(ValueError):
        create_gripper_pair(station.sdk, lambda: None)
    station.sdk.create_master_gripper.assert_not_called()
    assert not station.port.is_open


def test_configured_gripper_requires_a_right_arm_effector(station):
    with pytest.raises(RuntimeError, match="右臂驱动不支持连接主夹爪"):
        create_gripper_pair(object(), lambda: None)
    assert not station.port.is_open
    assert not station.port.writes


def test_changed_configuration_blocks_start(station):
    pair = create_gripper_pair(station.sdk, lambda: None)
    config = json.loads(station.path.read_bytes())
    config["trigger"]["press_deg"] = 18
    station.path.write_text(json.dumps(config))
    with pytest.raises(RuntimeError, match="已变更"):
        pair.open()
    station.sdk.init_effector.assert_not_called()


def test_serial_open_failure_closes_master(station):
    def fail():
        raise OSError("串口被占用")

    station.port.open = fail
    with pytest.raises(OSError, match="占用"):
        station.connect()
    with pytest.raises(RuntimeError, match="未连接"):
        station.pair.master.check()
    assert not station.port.writes


def test_reconnect_waits_for_a_new_release(station):
    pair = station.connect()
    _until(pair, lambda s: pair.ready)
    station.msg.value = 16
    _until(pair, lambda s: s["follower_goal"] == _GRIP_GOAL)
    station.sdk.is_connected.return_value = False
    with pytest.raises(RuntimeError, match="CAN"):
        pair.step()
    assert not pair.ready and station.port.reg[40] == 1
    writes = list(station.port.writes)
    station.sdk.is_connected.return_value = True
    pair.open()
    for _ in range(3):
        assert pair.step()["grip_requested"] is None
    assert not pair.ready and station.port.writes == writes
    station.msg.value = 56.49
    _until(pair, lambda s: pair.ready)
    assert station.port.writes.count(_GRIP) == 1
    station.sdk.init_effector.assert_called_once_with("agx_gripper")


@pytest.mark.parametrize(
    "field,value",
    [
        ("status_code", 0xC0),
        ("status_code", 0x41),
        ("status_code", 0),
        ("mode", "width"),
        ("force", float("nan")),
        ("force", 1.1),
        ("value", 4),
        ("value", 100.1),
    ],
)
def test_invalid_master_cannot_trigger_motion(station, field, value):
    pair = station.connect()
    station.msg.value = 15
    setattr(station.msg, field, value)
    with pytest.raises(RuntimeError):
        pair.step()
    assert not station.port.writes and not station.port.is_open
    with pytest.raises(RuntimeError, match="未连接"):
        pair.step()


def test_inconsistent_sdk_sample_cannot_trigger_motion(station):
    pair = station.connect()
    _until(pair, lambda s: pair.ready)

    class ChangingFrame:
        timestamp = time.time()

        @property
        def msg(self):
            self.timestamp += 0.001
            return station.msg

    station.msg.value = 15
    station.sdk.get_gripper_status.side_effect = ChangingFrame
    with pytest.raises(RuntimeError, match="跨帧"):
        pair.step()
    assert _GRIP not in station.port.writes
