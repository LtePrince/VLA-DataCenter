"""回位的串口行为。仅连接模拟左爪，不能发位置、使能或全状态读取。"""

from unittest.mock import Mock

import pytest
from test_gripper_2080 import _DISABLE, _READ_ENABLE
from test_gripper_2080 import opening_station as opening_station
from test_gripper_auto_open import _finish_opening, _take_over
from test_gripper_shadow import rig as rig

from vla_datacenter.drivers.gripper import ST3215Gripper, st3215
from vla_datacenter.runtime.home_gripper import open_home_release

_RELEASE = [_DISABLE, _READ_ENABLE, _READ_ENABLE]


@pytest.mark.parametrize("enabled", [0, 1])
def test_direct_release_does_not_enter_shadow_takeover(opening_station, enabled):
    station = opening_station
    station.make()  # 生成配置，不打开设备。
    link = station.link
    link.reg[40] = enabled
    link.set_word(42, 1966)
    link.set_word(56, 2015)
    link.set_word(67, 2016)
    link.set_word(58, 0x8000 + 50)
    link.set_word(60, 40)
    with open_home_release(lambda: None):
        assert not link.closed and not link.reg[40]
        assert link.packets == _RELEASE
    assert link.closed and link.packets == _RELEASE


def test_direct_release_does_not_claim_occupied_port(opening_station, monkeypatch):
    station = opening_station
    station.make()
    monkeypatch.setattr(st3215, "_serial", Mock(side_effect=RuntimeError("串口被占用")))
    with pytest.raises(RuntimeError, match="占用"):
        with open_home_release(lambda: None):
            pytest.fail("串口未独占时不能继续回位")
    assert not station.link.requests


@pytest.mark.parametrize("mode", ["observe", "follow"])
def test_direct_release_not_available_on_unmanaged_driver(opening_station, mode):
    driver = ST3215Gripper("sim", 1, lambda: None, follow=mode == "follow")
    driver.open()
    with pytest.raises(RuntimeError, match="托管"):
        driver.release_for_home()
    driver.close()
    assert not opening_station.link.requests


def test_no_gripper_config_never_opens_port(monkeypatch):
    monkeypatch.delenv("VLA_GRIPPER_CONFIG", raising=False)
    port = Mock(side_effect=AssertionError("不允许串口操作"))
    monkeypatch.setattr(st3215, "_serial", port)
    with open_home_release(lambda: None):
        pass
    port.assert_not_called()


def test_shadow_home_does_not_wait_for_alignment_or_move_grippers(opening_station):
    station = opening_station
    pair = _take_over(station, 2699)
    _finish_opening(station, pair)
    station.robot.msg.value = 11
    station.link.set_word(56, 1966)
    station.link.set_word(60, 80)
    station.robot.move_gripper_deg.reset_mock()
    station.robot.get_gripper_status = Mock(side_effect=AssertionError("不应采样右爪"))
    count = len(station.link.packets)
    pair.pause_for_home()
    with pytest.raises(RuntimeError, match="暂停"):
        pair.step()
    station.clock.sleep(8)
    pair.resume_after_home()
    pair.close()
    assert station.link.packets[count:] == _RELEASE
    assert station.link.closed and not station.link.reg[40]
    station.robot.move_gripper_deg.assert_not_called()
