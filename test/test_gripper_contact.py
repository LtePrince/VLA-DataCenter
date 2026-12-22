"""右端作为手动控制器，左端使用内存串口模拟物体、负载、限矩与释放。"""

import pytest
from test_gripper_2080 import _check_release
from test_gripper_2080 import opening_station as opening_station
from test_gripper_auto_open import _finish_opening, _position, _take_over
from test_gripper_shadow import rig as rig

from vla_datacenter.configs.gripper import load_gripper_config


@pytest.fixture
def grasp(opening_station):
    station = opening_station
    pair = _take_over(station, 2699)
    _finish_opening(station, pair)

    def tick(angle, position, load):
        _position(station, position)
        station.robot.msg.value = angle
        station.link.set_word(60, load)
        station.clock.sleep(0.04)
        return pair.step()

    assert tick(54, 2699, 0)["command_count"] == 2667
    try:
        yield station, tick
    finally:
        pair.close()
        _check_release(station.link)


def test_manual_clamp_increments_then_holds_and_releases(grasp):
    station, tick = grasp
    link = station.link
    # 已到达物体表面。手指继续捏，左端静止且有闭合方向负载。
    sample = tick(54, 2670, 80)
    assert sample["command_count"] == 2664
    for expected, load in [(2661, 92), (2658, 120), (2655, 172)]:
        sample = tick(50, 2670, load)
        assert sample["follower_phase"] == "tightening"
        assert sample["command_count"] == expected
        assert link.profiles[-1] == (5, 0, 100)
    written = link.commands.copy()
    for _ in range(10):
        sample = tick(50, 2670, 200)
        assert sample["command_count"] is None
        assert sample["follower_phase"] == "holding"
        assert sample["follower_load"] == sample["follower_torque_limit"] == 200
    assert link.commands == written and link.reg[40]
    # 释放时可能仍有上一周期的负载，随后张开一帧负载带反向位。
    assert tick(56.438, 2670, 200)["command_count"] == 2699
    sample = tick(56.438, 2685, 1024 + 200)
    assert sample["follower_phase"] == "following"
    assert sample["follower_load"] == 200 and sample["follower_load_reverse"]
    assert tick(56.438, 2699, 0)["command_count"] is None
    assert all(packet[1] == 41 for packet in link.writes)


def test_grip_does_not_ratchet_past_intent_or_lead(grasp):
    station, tick = grasp
    tick(54, 2670, 40)
    for _ in range(5):
        assert tick(54, 2670, 40)["command_count"] is None
    assert station.link.commands[-1] == 2664
    for _ in range(18):
        tick(46, 2670, 75)
    assert station.link.commands[-1] == 2670 - 32
    assert min(station.link.commands) == 2670 - 32
    # 大幅松手先确认第二个新样本，随后立即替换夹持目标。
    assert tick(57, 2670, 75)["command_count"] is None
    assert tick(57, 2670, 75)["command_count"] == 2699


@pytest.mark.parametrize("motion", ["speed", "moving", "position"])
def test_small_motion_after_contact_cannot_trigger_fast_closing(grasp, motion):
    station, tick = grasp
    link = station.link
    assert tick(54, 2670, 80)["command_count"] == 2664
    assert tick(50, 2670, 80)["command_count"] == 2661
    assert link.profiles[-1] == (5, 0, 100)
    # 物体受压后稍有位移，右手仍要求闭合。必须先等反馈重新稳定。
    link.set_word(58, int(motion == "speed"))
    link.reg[66] = int(motion == "moving")
    actual = 2668 if motion == "position" else 2670
    assert tick(50, actual, 80)["command_count"] is None
    assert link.commands == [2699, 2667, 2664, 2661]
    link.set_word(58, 0)
    link.reg[66] = 0
    assert tick(50, actual, 80)["command_count"] == 2658
    assert link.profiles[-1] == (5, 0, 100)
    assert tick(56.438, actual, 80)["command_count"] == 2699


def test_saturated_follower_rejects_new_closing_command_after_release(grasp):
    station, tick = grasp
    assert tick(56.438, 2670, 0)["command_count"] == 2699
    # 尚未重新进入闭合状态也要尊重当前限矩。
    for _ in range(3):
        assert tick(54, 2699, 200)["command_count"] is None
    assert station.link.commands == [2699, 2667, 2699]
    assert tick(54, 2699, 0)["command_count"] == 2667


@pytest.mark.parametrize("load", [0, 1024 + 100])
def test_no_grip_on_zero_or_opposite_load(grasp, load):
    station, tick = grasp
    with pytest.raises(RuntimeError, match="未跟上"):
        for _ in range(6):
            tick(53, 2699, load)
    assert station.link.closed


def test_opening_obstruction_is_not_a_grip(grasp):
    station, tick = grasp
    tick(54, 2670, 60)
    assert tick(56.438, 2670, 60)["command_count"] == 2699
    with pytest.raises(RuntimeError, match="未跟上"):
        for _ in range(5):
            tick(56.438, 2670, 1024 + 200)
    assert station.link.closed


@pytest.mark.parametrize(
    ("fault", "message"),
    [
        ("limit", "限矩"),
        ("over", "负载"),
        ("lost", "失锁"),
        ("stale", "反馈过期"),
        ("fault", "舵机故障"),
        ("hot", "温度 55°C"),
        ("goal", "改写"),
        ("lag", "跟踪偏差过大"),
    ],
)
def test_hold_does_not_mask_faults(grasp, fault, message):
    station, tick = grasp
    link = station.link
    assert tick(54, 2699, 200)["follower_phase"] == "holding"
    if fault == "limit":
        link.set_word(48, 190)
    if fault == "lost":
        station.robot.locked = False
    if fault == "stale":
        station.robot.delay = 0.11
    if fault == "fault":
        link.reg[65] = 1
    if fault == "hot":
        link.reg[63] = 55
    if fault == "goal":
        link.set_word(42, 2650)
    if fault == "lag":
        station.link.set_word(56, 2675)
        tick(55, 2675, 0)
    with pytest.raises(RuntimeError, match=message):
        tick(54, 2645 if fault == "lag" else 2699, 201 if fault == "over" else 140)
    assert link.closed


def test_mapping_preserves_calibration_and_endpoints(opening_station):
    opening_station.make()
    config = load_gripper_config()
    assert config.master_spring.force_n == 0.3
    assert config.master_spring.command_deg == 63.985
    assert config.calibration.target(56.438) == 2274
    assert config.follow_target(55.49) == config.follow_target(100) == 2699
    assert config.follow_target(40) == 2325
    assert config.follow_target(30) == 2082
    assert config.follow_target(24.26) == 1944
    assert config.follow_target(19.5) == config.follow_target(4.1) == 1931
    assert config.command_limits == (1931, 2699)
    assert config.contact_lead_counts == 156
    counts = [config.follow_target(i / 10) for i in range(41, 1001)]
    assert counts == sorted(counts)
    with pytest.raises(RuntimeError, match="回绕"):
        config.follow_target(0.1)


def _deep_grip(grasp):
    station, tick = grasp
    link = station.link
    # 先在 2670 处接触，普通捏合最多领先 32 格。
    for _ in range(15):
        tick(50, 2670, 85)
    assert link.commands[-1] == 2638
    written = len(link.commands)
    assert tick(19.5, 2670, 85)["command_count"] is None
    for limit in (250, 300, 350, 400):
        sample = tick(19.5, 2670, 85)
        assert sample["command_count"] is None
        assert sample["follower_torque_limit"] == limit
        previous = link.commands[-1]
        sample = tick(19.5, 2670, 85)
        assert sample["command_count"] == previous - 3
        assert sample["follower_torque_limit"] == limit
    # 连续深捏、方向正确、仍低于限矩时才低速加紧。
    for _ in range(45):
        tick(19.5, 2670, 85)
    expected = list(range(2635, 2514, -3)) + [2514]
    assert link.commands[written:] == expected
    assert link.profiles[written:] == [(5, 0, 100)] * len(expected)
    assert 2670 - min(link.commands) == 156


def test_deep_grip_stops_at_35_mm_then_releases(grasp):
    station, tick = grasp
    _deep_grip(grasp)
    assert tick(19.5, 2670, 195)["follower_phase"] == "holding"
    assert tick(56.438, 2670, 200)["command_count"] is None
    assert tick(56.438, 2670, 200)["command_count"] == 2699
    assert station.link.profiles[-1] == (100, 0, 3000)
    assert all(packet[1] in (41, 48) for packet in station.link.writes)
    assert station.link.reg[48:50] == bytes((200, 0))


@pytest.mark.parametrize("angle", [19.51, 20, 25])
def test_relaxing_reduces_extra_pressure_on_thick_object(grasp, angle):
    station, tick = grasp
    _deep_grip(grasp)
    sample = tick(angle, 2670, 200)
    assert sample["command_count"] == 2670 - 32
    assert sample["follower_torque_limit"] == 200
    assert station.link.reg[40]


def test_deep_grip_still_respects_limit_and_actual_issued_distance(grasp):
    station, tick = grasp
    for load in (200, 200, 250, 300, 350):
        tick(19, 2699, load)
    for _ in range(15):
        assert tick(19, 2699, 400)["follower_phase"] == "holding"
    assert station.link.commands == [2699, 2667]
    with pytest.raises(RuntimeError, match="跟踪偏差过大"):
        tick(19, 2628, 100)


def test_deep_grip_excess_error_still_stops(grasp):
    station, tick = grasp
    _deep_grip(grasp)
    with pytest.raises(RuntimeError, match="跟踪偏差过大"):
        tick(19.5, 2677, 80)
    assert station.link.commands[-1] == 2514


def test_deep_grip_no_further_closure_on_load_loss(grasp):
    station, tick = grasp
    _deep_grip(grasp)
    with pytest.raises(RuntimeError, match="未跟上"):
        for _ in range(6):
            tick(19.5, 2670, 0)
    assert station.link.commands[-1] == 2514


@pytest.mark.parametrize(
    ("key", "value"),
    [
        ("min_count", 1930),
        ("min_count", 1944),
        ("full_grip_deg", 25),
        ("max_contact_lead_mm", 35.01),
        ("max_contact_lead_mm", 0),
        ("torque_pct", 41),
        ("torque_pct", 20),
        ("torque_pct", True),
    ],
)
def test_reject_invalid_squeeze_before_any_io(opening_station, key, value):
    opening_station.config["squeeze"][key] = value
    with pytest.raises(ValueError):
        opening_station.make()
    assert not opening_station.link.requests
