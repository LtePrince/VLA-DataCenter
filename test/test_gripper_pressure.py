"""模拟薄物体接触，区分舵机的压力目标、实际位置和空载闭合点。"""

import pytest
from test_gripper_2080 import opening_station as opening_station
from test_gripper_auto_open import _position, _take_over
from test_gripper_cadence import _step
from test_gripper_endpoints import _reach
from test_gripper_endpoints import tracking as tracking
from test_gripper_shadow import rig as rig
from test_gripper_torque import _limit, _limits


def _press(station, pair, actual=1933):
    _reach(station, pair, 19.5, 1931)
    _position(station, actual)
    station.link.set_word(60, 85)
    for _ in range(65):
        _step(station, pair, 40)


@pytest.mark.parametrize(
    ("actual", "floor"), [(1931, 1780), (1933, 1780), (1943, 1787)]
)
def test_sustained_deep_contact_moves_beyond_calibration(tracking, actual, floor):
    station, pair = tracking
    _press(station, pair, actual)
    link = station.link
    start = link.commands.index(1931)
    steps = link.commands[start:]
    assert steps[-1] == floor and actual - floor <= 156
    assert all(0 < a - b <= 3 for a, b in zip(steps, steps[1:]))
    assert all(p == (5, 0, 100) for p in link.profiles[start:])
    assert _limits(link) == [250, 300, 350, 400]
    assert _step(station, pair, 40)["command_count"] is None
    station.robot.msg.value = 56.438
    assert _step(station, pair, 40)["command_count"] == actual
    assert _limit(link) == 200
    assert _step(station, pair, 40)["command_count"] == actual + 32


@pytest.mark.parametrize("reason", ["zero", "reverse", "relax", "stale"])
def test_pre_send_probe_cancels_pressure_without_pushing(tracking, reason):
    station, pair = tracking
    _press(station, pair)
    link = station.link
    assert link.commands[-1] == 1780
    station.robot.move_gripper_deg.reset_mock()
    if reason == "zero":
        link.set_word(60, 0)
    if reason == "reverse":
        link.set_word(60, 0x400 | 85)
    if reason == "relax":
        station.robot.msg.value = 19.51
    if reason == "stale":
        station.robot.delay = 0.04
    station.clock.sleep(0.04)
    pair.check_before_send()
    assert link.commands[-1] == 1933 and _limit(link) == 200
    assert link.profiles[-1] == (5, 0, 100)
    station.robot.move_gripper_deg.assert_not_called()


def test_no_pressure_for_empty_close_single_contact_or_shallow_grip(tracking):
    station, pair = tracking
    link = station.link
    _reach(station, pair, 19.5, 1931)
    for _ in range(6):
        assert _step(station, pair, 40)["command_count"] is None
    link.set_word(60, 85)
    assert _step(station, pair, 40)["command_count"] is None
    station.robot.msg.value = 19.6
    for _ in range(6):
        _step(station, pair, 40)
    assert min(link.commands) == 1931 and _limit(link) == 200


def test_pressure_does_not_override_servo_limit(tracking):
    station, pair = tracking
    station.link.set_word(9, 1900)
    _press(station, pair)
    assert min(station.link.commands) == 1900


def test_release_while_compressed_does_not_reissue_pressure(tracking):
    station, pair = tracking
    _press(station, pair)
    _position(station, 1921)
    station.link.set_word(60, 0)
    assert _step(station, pair)["command_count"] == 1931
    assert _step(station, pair)["command_count"] is None
    _position(station, 1931)
    assert _step(station, pair, 40)["command_count"] is None
    assert _limit(station.link) == 200


@pytest.mark.parametrize(
    ("register", "value", "reason"),
    [
        (56, 1779, "实测位置"),
        (42, 1781, "改写"),
        (63, 55, "温度"),
        (60, 401, "达到限矩"),
    ],
)
def test_pressure_preserves_fault_guards(tracking, register, value, reason):
    station, pair = tracking
    _press(station, pair)
    station.link.set_word(register, value)
    with pytest.raises(RuntimeError, match=reason):
        _step(station, pair, 40)
    assert not station.link.reg[40] and _limit(station.link) == 200


@pytest.mark.parametrize(
    "actual,old_goal", [(1933, 1780), (1937, 1780), (2181, 1780), (2699, 1930)]
)
def test_disabled_pressure_goal_overwritten_with_verified_position(
    opening_station, actual, old_goal
):
    station = opening_station
    station.link.set_word(42, old_goal)
    pair = _take_over(station, actual)
    assert station.link.commands == [actual]
    pair.close()


@pytest.mark.parametrize(
    "field,value",
    [
        ("pressure_min_count", 1779),
        ("pressure_min_count", 1931),
        ("closed_count", 1920),
        ("offset_raw", 1),
    ],
)
def test_reject_incompatible_pressure_calibration(opening_station, field, value):
    block = "squeeze" if field == "pressure_min_count" else "calibration"
    opening_station.config[block][field] = value
    with pytest.raises(ValueError):
        opening_station.make()
    assert not opening_station.link.requests


def test_replay_loaded_compression_then_release_within_pressure_range(tracking):
    station, pair = tracking
    _press(station, pair)
    # 旧系统曾有实测 1787、闭合负载 56 的记录。按 100 格/秒模拟压缩和退回。
    station.link.set_word(60, 56)
    for actual in [*range(1933, 1787, -4), 1787, 1787]:
        _position(station, actual)
        sample = _step(station, pair, 40)
        assert sample["follower_count"] == actual
        if actual < 1921:
            assert sample["follower_mm"] == 0
        assert sample["command_count"] is None
    assert station.link.commands[-1] == 1780
    station.robot.msg.value = 56.438
    station.link.set_word(60, 0)
    assert _step(station, pair)["command_count"] == 1931
    assert _limit(station.link) == 200
    for actual in range(1791, 1928, 4):
        _position(station, actual)
        assert _step(station, pair, 40)["command_count"] is None
    _position(station, 1931)
    assert _step(station, pair, 40)["command_count"] == 1963
    _position(station, 1920)
    with pytest.raises(RuntimeError, match="跟踪偏差过大.*偏差 43"):
        _step(station, pair, 40)


def _release_compressed(station, pair, position=1790, angle=25.671, load=16):
    _press(station, pair)
    _position(station, position)
    station.link.set_word(60, 24)
    station.robot.msg.value = angle
    assert _step(station, pair)["command_count"] == 1931
    assert _limit(station.link) == 200
    station.link.set_word(60, load)


@pytest.mark.parametrize(
    "start,actual,angle,load", [(1790, 1791, 25.671, 16), (1796, 1796, 21.930, 56)]
)
def test_release_tolerates_slow_reversal_and_uses_latest_input(
    tracking, start, actual, angle, load
):
    station, pair = tracking
    _release_compressed(station, pair, start, angle, load)
    writes = station.link.writes
    # 两次现场报错均发生在低速退回 1931 时，模拟约 200 ms 后才明显张开。
    for i in range(10):
        _position(station, start if i < 4 else actual)
        sample = _step(station, pair, 20.1)
        assert pair.ready and sample["command_count"] is None
        assert sample["follower_goal"] == 1931 and sample["follower_mm"] == 0
    for pos in range(start + 4, 1928, 4):
        _position(station, pos)
        station.robot.msg.value = 56.438 if pos < 1880 else 24.26
        assert _step(station, pair, 40)["command_count"] is None
    assert station.link.writes == writes
    _position(station, 1931)
    assert _step(station, pair, 40)["command_count"] == 1944
    assert _limit(station.link) == 200


def test_regrip_during_retraction_requires_fresh_release_afterwards(tracking):
    station, pair = tracking
    _release_compressed(station, pair)
    for pos in (1795, 1800, 1805, 1810):
        _position(station, pos)
        assert _step(station, pair, 40)["command_count"] is None
    station.robot.msg.value = 18
    for pos in (1815, 1870, 1931, 1934):
        _position(station, pos)
        assert _step(station, pair, 40)["command_count"] is None
    # 退回时右手曾松开。最新 20° 映射到 1933，仍小于当前开度。
    station.robot.msg.value = 20
    assert _step(station, pair, 40)["command_count"] is None
    assert _limit(station.link) == 200
    station.robot.msg.value = 26
    assert _step(station, pair, 40)["command_count"] == 1966


@pytest.mark.parametrize(("load", "ticks"), [(0, 14), (16, 14), (200, 4)])
def test_retraction_cannot_stall_beyond_calibration(tracking, load, ticks):
    station, pair = tracking
    _press(station, pair)
    _position(station, 1787)
    station.link.set_word(60, 0)
    assert _step(station, pair, 40)["command_count"] == 1931
    station.link.set_word(60, load)
    writes = station.link.writes
    # 手柄反复换向、左爪抖动以及补读都不能延长撤压等待。
    for i in range(ticks):
        station.robot.msg.value = 12 if i % 2 else 55
        _position(station, 1787 + i % 2)
        assert _step(station, pair, 20)["command_count"] is None
    assert station.link.writes == writes
    with pytest.raises(RuntimeError, match="撤压无进展"):
        _step(station, pair, 21)
    assert not station.link.reg[40] and _limit(station.link) == 200


def test_slow_retraction_has_an_overall_deadline(tracking):
    station, pair = tracking
    _release_compressed(station, pair)
    # 每 200 ms 进展三格，单次检查合格，但不能无限期停在加压区。
    for i in range(1, 75):
        _position(station, 1790 + 3 * (i // 5))
        assert _step(station, pair, 40)["command_count"] is None
    with pytest.raises(RuntimeError, match="撤压超时"):
        _step(station, pair, 41)
    assert not station.link.reg[40] and station.link.commands[-1] == 1931


@pytest.mark.parametrize(
    ("address", "value", "message"),
    [
        (42, 1930, "改写"),
        (56, 1786, "实测位置"),
        (60, 201, "负载"),
        (63, 55, "温度"),
        (48, 250, "限矩"),
    ],
)
def test_retraction_never_defers_servo_faults(tracking, address, value, message):
    station, pair = tracking
    _release_compressed(station, pair)
    station.link.set_word(address, value)
    station.clock.sleep(0.04)
    with pytest.raises(RuntimeError, match=message):
        pair.check_before_send()
    assert not station.link.reg[40] and station.link.commands[-1] == 1931


@pytest.mark.parametrize("reason", ["loss", "relax", "stale"])
def test_no_automatic_fast_reclose_after_pressure_cancel(tracking, reason):
    station, pair = tracking
    link = station.link
    station.robot.msg.value = 19.5
    for _ in range(40):
        goal = _step(station, pair, 40)["command_count"]
        if goal is not None:
            _position(station, max(2050, goal))
            if goal < 2050:
                break
    link.set_word(60, 85)
    for _ in range(60):
        _step(station, pair, 40)
    assert link.commands[-1] == 1894
    if reason == "loss":
        link.set_word(60, 0)
    elif reason == "stale":
        station.robot.delay = 0.040
    else:
        station.robot.msg.value = 19.51
    assert _step(station, pair, 40)["command_count"] == 2050
    for _ in range(5):
        assert _step(station, pair, 40)["command_count"] is None
    station.robot.delay = 0
    station.robot.msg.value = 56.438
    assert _step(station, pair, 40)["command_count"] is None
    assert _step(station, pair, 40)["command_count"] == 2082


@pytest.mark.parametrize(
    ("actual", "goal", "feedback"),
    [
        (2181, 1780, 2180),
        (1936, 1779, 1936),
        (1936, 1780, 1937),
    ],
)
def test_disabled_pressure_target_requires_safe_position(
    opening_station, actual, goal, feedback
):
    station = opening_station
    _position(station, actual)
    station.link.set_word(42, goal)
    station.link.set_word(67, feedback)
    with pytest.raises(RuntimeError, match="目标"):
        station.make().open()
    assert not station.link.writes


def test_field_sample_during_compression_keeps_tightening(tracking):
    station, pair = tracking
    link = station.link
    _reach(station, pair, 9.377, 1931)
    link.set_word(60, 40)
    link.set_word(58, 0x8000 | 50)
    link.reg[66] = 1
    # 模拟带载压缩，直到现场的 1912 / 1907。每帧更新真实反馈。
    for _ in range(30):
        goal = _step(station, pair, 40)["command_count"]
        if goal is not None:
            _position(station, max(1912, goal))
            if goal == 1907:
                break
    assert link.commands[-1] == 1907
    sample = _step(station, pair, 20)
    assert (sample["follower_count"], sample["follower_goal"]) == (1912, 1907)
    assert sample["follower_load"] == 40 and sample["master_deg"] == 9.377
    # 超过 100 ms 仍有同向负载，补读和普通采样均应识别夹持。
    station.clock.sleep(0.04)
    pair.check_before_send()
    for _ in range(20):
        _step(station, pair, 20)
    assert _limits(link) == [250, 300, 350, 400]
    assert link.commands[-1] < 1907
    station.robot.msg.value = 56.438
    assert _step(station, pair, 20)["command_count"] == 1931
    assert _limit(link) == 200
