"""独立回位与影子中回位的夹爪接管顺序。"""

import json
import struct
from unittest.mock import Mock

import pytest

from vla_datacenter.runtime.home_gripper import open_home_release

from .test_gripper_2080 import _CONTACT, _DISABLE, _GRIP, _GRIP_GOAL, _OPEN, _until
from .test_gripper_2080 import station as station
from .test_home_gripper import _finish


@pytest.mark.parametrize("enabled", [0, 1])
def test_standalone_home_first_disables_without_taking_over(station, enabled):
    port = station.port
    port.reg[40] = enabled
    struct.pack_into("<H", port.reg, 42, _GRIP_GOAL)
    struct.pack_into("<H", port.reg, 56, 381)
    with open_home_release(lambda: None):
        assert port.is_open and not port.reg[40]
        assert port.writes == [_DISABLE]
    assert not port.is_open and port.writes == [_DISABLE]
    station.sdk.init_effector.assert_not_called()


def test_occupied_port_prevents_home(station, monkeypatch):
    monkeypatch.setattr(station.port, "open", Mock(side_effect=OSError("串口被占用")))
    with pytest.raises(OSError, match="占用"):
        with open_home_release(lambda: None):
            pytest.fail("串口未独占时不能继续回位")
    assert not station.port.writes


@pytest.mark.parametrize("mode", ["off", "observe"])
def test_unmanaged_home_never_opens_port(station, monkeypatch, mode):
    if mode == "off":
        monkeypatch.delenv("VLA_GRIPPER_CONFIG")
    else:
        port = json.loads(station.path.read_bytes())["port"]
        station.path.write_text(
            json.dumps({"mode": "observe", "port": port, "servo_id": 1})
        )
    with open_home_release(lambda: None) as home:
        assert home is None and not station.port.is_open
    assert not station.port.writes
    station.sdk.init_effector.assert_not_called()


def test_shadow_home_waits_for_new_release_before_rearming(station):
    pair = station.connect()
    _until(pair, lambda _: pair.ready)
    station.msg.value = 18
    _until(pair, lambda s: s["follower_count"] == _CONTACT)
    writes = station.port.writes
    assert writes[-1] == _GRIP
    station.sdk.get_gripper_status.reset_mock()
    station.sdk.move_gripper_deg.reset_mock()
    pair.drain(lambda: None)
    home = pair.pause_for_home()
    assert writes[-2:] == [_GRIP, _DISABLE] and not station.port.reg[40]
    with pytest.raises(RuntimeError, match="暂停"):
        pair.step()
    _finish(home)
    assert writes[-4:] == [_GRIP, _DISABLE, _OPEN, _DISABLE]
    assert station.port.is_open and not station.port.reg[40]
    station.sdk.get_gripper_status.assert_not_called()
    station.sdk.move_gripper_deg.assert_not_called()

    pair.resume_after_home()
    for _ in range(3):
        assert pair.step()["grip_requested"] is None
        assert not pair.ready
    station.msg.value = 56.49
    _until(pair, lambda _: pair.ready)
    assert writes.count(_GRIP) == 1 and writes[-1] == _OPEN
    station.sdk.init_effector.assert_called_once_with("agx_gripper")
