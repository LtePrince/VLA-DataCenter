"""模拟 2080 主爪深捏和左爪接触，检查 RAM48 限矩与位置指令的顺序。"""

import logging
from unittest.mock import Mock

import pytest
from test_gripper_2080 import _DISABLE, _READ_ENABLE
from test_gripper_2080 import opening_station as opening_station
from test_gripper_auto_open import _finish_opening, _take_over
from test_gripper_cadence import _step
from test_gripper_shadow import rig as rig

_READ_LIMIT = bytes((2, 48, 2))
_WRITE_LIMIT = bytes((3, 48))


def _limits(link):
    return [
        int.from_bytes(packet[2:], "little")
        for packet in link.writes
        if packet.startswith(_WRITE_LIMIT)
    ]


def _limit(link):
    return int.from_bytes(link.reg[48:50], "little")


def _check_cleanup(link, *, final_limit=200):
    assert link.closed and not link.reg[40] and _limit(link) == final_limit
    assert link.commands == [2699, 2667] and _limits(link) == [250, 200]
    packets = link.packets
    disable = packets.index(_DISABLE)
    restore = packets.index(_WRITE_LIMIT + (200).to_bytes(2, "little"))
    assert _READ_ENABLE in packets[disable + 1 : restore]
    assert _READ_LIMIT in packets[restore + 1 :]
    assert _READ_ENABLE in packets[restore + 1 :]


@pytest.fixture
def contact(opening_station):
    station = opening_station
    pair = _take_over(station, 2699)
    _finish_opening(station, pair)
    station.robot.msg.value = 54
    assert _step(station, pair, 40)["command_count"] == 2667
    assert _limit(station.link) == 200 and not _limits(station.link)
    # 左爪停在物体表面，速度为零，闭合方向负载已达原限矩。
    station.link.set_word(60, 200)
    station.robot.msg.value = 19.5
    try:
        yield station, pair
    finally:
        pair.close()


@pytest.fixture
def boosted(contact):
    station, pair = contact
    assert _step(station, pair, 40)["command_count"] is None
    assert not _limits(station.link)
    assert _step(station, pair, 40)["command_count"] is None
    assert _limits(station.link) == [250]
    assert _limit(station.link) == 250
    return station, pair


def test_alternate_boost_and_tightening_then_hold_and_release(boosted):
    station, pair = boosted
    link = station.link
    for limit, goal in [(250, 2664), (300, 2661), (350, 2658), (400, 2655)]:
        # 每次升限后都有回读，升限这一帧没有位置包。
        written = _WRITE_LIMIT + limit.to_bytes(2, "little")
        assert link.packets[-2:] == [written, _READ_LIMIT]
        assert link.writes[-1] == written
        # 中间帧保持原位，下一稳定控制帧仅低速收紧 3 格。
        sample = _step(station, pair)
        assert sample["command_count"] is None and _limit(link) == limit
        sample = _step(station, pair)
        assert sample["command_count"] == goal
        assert sample["follower_torque_limit"] == _limit(link) == limit
        assert link.profiles[-1] == (5, 0, 100)
        if limit < 400:
            sample = _step(station, pair, 40)
            assert sample["command_count"] is None
            assert sample["follower_torque_limit"] == _limit(link) == limit + 50
    assert _limits(link) == [250, 300, 350, 400]
    assert link.commands == [2699, 2667, 2664, 2661, 2658, 2655]
    link.set_word(60, 400)
    for _ in range(2):
        sample = _step(station, pair, 40)
        assert sample["follower_phase"] == "holding"
        assert sample["command_count"] is None and _limit(link) == 400

    # 大幅松手的首帧仍读到原负载，也应先降限。位置指令仍需确认跳变。
    station.robot.msg.value = 56.438
    assert _step(station, pair, 40)["command_count"] is None
    assert _limit(link) == 200 and link.reg[40] == 1
    link.set_word(60, 200)
    assert _step(station, pair, 40)["command_count"] == 2699
    assert _limits(link) == [250, 300, 350, 400, 200]
    assert link.commands == [2699, 2667, 2664, 2661, 2658, 2655, 2699]


def test_deep_grip_diagnostics_flush_after_control_stops(boosted, caplog):
    station, pair = boosted
    caplog.set_level(logging.INFO, logger="vla_datacenter.runtime.grip_diagnostics")
    station.robot.msg.value = 19
    station.link.set_word(69, 0x8000 + 42)
    assert _step(station, pair, 40)["command_count"] == 2664
    station.robot.msg.value = 25
    _step(station, pair, 40)
    assert "深捏" not in caplog.text
    pair.close()
    messages = [m for m in caplog.messages if "深捏" in m]
    assert len(messages) == 1
    assert "右爪最小 19.00°" in messages[0]
    assert "采样 3 次，接触 3 次，运动 0 次，收紧 1 步" in messages[0]
    assert "峰值闭合负载 200，电流峰值原值 42，最高限矩 250" in messages[0]
    assert "末次实测 2699 格，目标 2664 格" in messages[0]


@pytest.mark.parametrize("reason", ["relaxed", "unloaded"])
def test_intermediate_tick_can_restore_normal_limit(boosted, reason):
    station, pair = boosted
    if reason == "relaxed":
        station.robot.msg.value = 25
    else:
        station.link.set_word(60, 0)
    sample = _step(station, pair)
    assert sample["command_count"] is None and sample["follower_torque_limit"] == 200
    assert _limits(station.link) == [250, 200]
    assert _limit(station.link) == 200 and station.link.reg[40] == 1
    assert station.link.commands == [2699, 2667]


@pytest.mark.parametrize(
    "condition",
    ["unloaded", "shallow", "spike", "reverse", "cached", "opening", "reverse_travel"],
)
def test_requires_two_fresh_deep_grips_and_forward_contact(contact, condition):
    station, pair = contact
    if condition == "unloaded":
        station.link.set_word(60, 0)
    elif condition == "shallow":
        station.robot.msg.value = 19.51
    elif condition == "reverse":
        station.link.set_word(60, 1024 + 200)
    elif condition == "opening":
        station.link.set_word(58, 1)
    _step(station, pair, 40)
    if condition == "reverse_travel":
        station.link.set_word(56, 2701)
    elif condition == "spike":
        station.robot.msg.value = 54
    elif condition == "cached":
        station.robot.get_gripper_status = Mock(
            return_value=station.robot.get_gripper_status()
        )
    _step(station, pair, 40)
    assert not _limits(station.link) and _limit(station.link) == 200
    assert pair.ready


@pytest.mark.parametrize(
    ("cause", "message"),
    [("stop", None), ("lock", "失锁"), ("voltage", "电压"), ("external", "限矩")],
)
def test_shutdown_confirms_disable_before_restoring_ram48(boosted, cause, message):
    station, pair = boosted
    link = station.link
    if cause == "lock":
        station.robot.locked = False
    elif cause == "voltage":
        link.reg[62] = 135
    elif cause == "external":
        link.set_word(48, 240)
    if cause == "stop":
        pair.close()
    else:
        with pytest.raises(RuntimeError, match=message):
            _step(station, pair)
    _check_cleanup(link)


def test_missing_first_boost_ack_restores_without_retry(contact, monkeypatch):
    station, pair = contact
    link = station.link
    _step(station, pair, 40)
    write = link.write

    def lose_boost_ack(request):
        size = write(request)
        if request[4:6] == _WRITE_LIMIT:
            link.failure = None  # 允许随后的恢复指令收到应答。
        return size

    link.failure = "torque_no_ack"
    monkeypatch.setattr(link, "write", lose_boost_ack)
    with pytest.raises(RuntimeError, match="响应超时"):
        _step(station, pair, 40)
    _check_cleanup(link)


def test_restore_ack_without_register_change_is_an_error(boosted, monkeypatch):
    station, pair = boosted
    link = station.link
    write = link.write

    def acknowledge_without_restoring(request):
        size = write(request)
        if request[4:6] == _WRITE_LIMIT:
            link.set_word(48, 250)
        return size

    monkeypatch.setattr(link, "write", acknowledge_without_restoring)
    with pytest.raises(RuntimeError, match="未确认限矩恢复"):
        pair.close()
    _check_cleanup(link, final_limit=250)


@pytest.mark.parametrize(("address", "value"), [(48, 400), (48, 180), (16, 399)])
def test_boost_rejects_unexpected_starting_limit(opening_station, address, value):
    station = opening_station
    station.link.set_word(address, value)
    with pytest.raises(RuntimeError, match="限矩"):
        station.make().open()
    assert station.link.closed and not station.link.writes


def test_legacy_config_never_writes_torque(opening_station):
    station = opening_station
    station.config["squeeze"].pop("pressure_min_count", None)
    station.config["squeeze"].pop("torque_pct")
    pair = _take_over(station, 2699)
    _finish_opening(station, pair)
    station.robot.msg.value = 54
    assert _step(station, pair, 40)["command_count"] == 2667
    station.robot.msg.value = 19
    station.link.set_word(60, 200)
    for _ in range(8):
        sample = _step(station, pair, 40)
        assert sample["command_count"] is None
        assert sample["follower_torque_limit"] == 200
    pair.close()
    assert not _limits(station.link)


def test_cached_pressure_request_cannot_keep_boost_without_fresh_input(boosted):
    station, pair = boosted
    station.robot.get_gripper_status = Mock(
        return_value=station.robot.get_gripper_status()
    )
    assert _step(station, pair, 40)["command_count"] is None
    assert _limits(station.link) == [250, 200]
    assert station.link.commands == [2699, 2667]


def test_pre_send_probe_can_only_reduce_boost(boosted):
    station, pair = boosted
    station.robot.move_gripper_deg.reset_mock()
    station.clock.sleep(0.0478)
    pair.check_before_send()
    assert _limits(station.link) == [250]
    station.robot.msg.value = 56.438
    station.clock.sleep(0.04)
    pair.check_before_send()
    assert _limits(station.link) == [250, 200]
    assert station.link.commands == [2699, 2667]
    station.robot.move_gripper_deg.assert_not_called()


def test_cleanup_does_not_raise_an_externally_reduced_limit(boosted):
    station, pair = boosted
    station.link.set_word(48, 150)
    with pytest.raises(RuntimeError, match="未确认限矩恢复"):
        pair.close()
    assert _limits(station.link) == [250]
    assert not station.link.reg[40] and _limit(station.link) == 150


@pytest.mark.parametrize(("moving", "speed"), [(1, 0), (0, -50), (1, -50)])
def test_deep_grip_can_raise_limit_while_closing(contact, moving, speed):
    station, pair = contact
    link = station.link
    link.reg[66] = moving
    link.set_word(58, (0x8000 | -speed) if speed else 0)
    link.set_word(60, 40)
    for actual in (2695, 2692, 2689, 2686):
        link.set_word(56, actual)
        _step(station, pair, 20)
    assert _limits(link) == [250]
    assert _step(station, pair, 40)["command_count"] == 2664
    assert link.profiles[-1] == (5, 0, 100)
    assert _step(station, pair, 40)["follower_torque_limit"] == 300
    # 追平目标不升限，仍有同向负载时不因速度非零反复掉档。
    link.set_word(56, 2664)
    assert _step(station, pair, 40)["command_count"] == 2661
    assert _limit(link) == 300
    # 反向张开时不能继续增压。
    link.set_word(58, 50)
    assert _step(station, pair, 20)["follower_torque_limit"] == 200
    assert _limits(link) == [250, 300, 200]
