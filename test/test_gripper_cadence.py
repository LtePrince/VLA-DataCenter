"""用内存串口回放双臂 50 Hz 调用和夹爪较低频率的控制帧。"""

import logging
from unittest.mock import Mock

import pytest
from test_gripper_2080 import _READ_STATE, _check_release
from test_gripper_2080 import opening_station as opening_station
from test_gripper_auto_open import _finish_opening, _position, _take_over
from test_gripper_shadow import rig as rig


def _step(station, pair, ms=20):
    station.clock.sleep(ms / 1000)
    return pair.step()


def test_intermediate_sample_prevents_false_timeout_during_opening(opening_station):
    station = opening_station
    pair = _take_over(station, 2691)
    station.robot.msg.value = 56.65
    _position(station, 2692)
    reads = len(station.link.packets)
    # 两次调用合计 102.4 ms，实际相邻采样间隔分别只有 20.4 和 82 ms。
    sample = _step(station, pair, 20.4)
    assert station.link.packets[reads:] == [_READ_STATE]
    assert sample["master_deg"] == 56.65 and sample["follower_count"] == 2692
    assert sample["master_timestamp"] == station.clock.now - station.robot.delay
    assert sample["follower_timestamp"] == station.clock.now
    assert sample["command_count"] is None and not pair.ready
    station.robot.move_gripper_deg.assert_called_once()
    sample = _step(station, pair, 82)
    assert sample["command_count"] == 2699 and not pair.ready
    _position(station, 2699)
    # 两个控制帧各隔一个只读帧。只读帧不能提前确认到位，也不能清掉确认。
    for index in range(4):
        assert _step(station, pair)["command_count"] is None
        assert pair.ready == (index == 3)
    assert station.link.commands == [2691, 2699]
    assert station.robot.move_gripper_deg.call_count == 4
    pair.close()
    _check_release(station.link)


@pytest.fixture
def following(opening_station):
    station = opening_station
    pair = _take_over(station, 2699)
    _finish_opening(station, pair)
    station.robot.move_gripper_deg.reset_mock()
    try:
        yield station, pair
    finally:
        pair.close()
        _check_release(station.link)


def test_every_tick_samples_but_only_control_ticks_can_tighten(following):
    station, pair = following
    spring = station.robot.move_gripper_deg
    station.robot.msg.value = 54
    assert _step(station, pair)["command_count"] is None
    spring.assert_not_called()
    assert _step(station, pair)["command_count"] == 2667
    _position(station, 2670)
    for writes, load, goal in [(1, 80, 2664), (2, 92, 2661)]:
        station.link.set_word(60, load)
        sample = _step(station, pair)
        assert sample["command_count"] is None
        assert sample["follower_load"] == load
        assert sample["follower_count"] == 2670
        assert len(station.link.commands) == writes + 1
        assert spring.call_count == writes
        assert _step(station, pair)["command_count"] == goal
        assert spring.call_count == writes + 1
        station.robot.msg.value = 50
    assert station.link.commands == [2699, 2667, 2664, 2661]


def test_master_frame_seen_on_read_only_tick_controls_exactly_once(following):
    station, pair = following
    station.robot.msg.value = 52
    assert _step(station, pair)["command_count"] is None
    station.robot.get_gripper_status = Mock(
        return_value=station.robot.get_gripper_status()
    )
    assert _step(station, pair)["command_count"] == 2667
    for position in (2680, 2667):
        _position(station, position)
        sample = _step(station, pair)
        assert sample["follower_count"] == position
        assert sample["command_count"] is None
    assert station.link.commands == [2699, 2667]
    station.robot.move_gripper_deg.assert_called_once()


def test_intermediate_sample_cannot_confirm_jump(following):
    station, pair = following
    station.robot.msg.value = 35
    assert _step(station, pair)["command_count"] is None
    assert _step(station, pair)["command_count"] is None
    # 中间帧回到休止位，前后两个孤立尖峰不能合成一次闭合请求。
    station.robot.msg.value = 56.438
    assert _step(station, pair)["command_count"] is None
    station.robot.msg.value = 35
    assert _step(station, pair)["command_count"] is None
    assert _step(station, pair)["command_count"] is None
    assert _step(station, pair)["command_count"] == 2667
    assert station.link.commands == [2699, 2667]


def test_intermediate_reads_cannot_extend_stall_timeout(following):
    station, pair = following
    station.robot.msg.value = 54
    assert _step(station, pair, 40)["command_count"] == 2667
    for _ in range(4):
        assert _step(station, pair)["command_count"] is None
    with pytest.raises(RuntimeError, match="未跟上"):
        _step(station, pair, 21)
    assert station.link.commands == [2699, 2667]


def test_start_position_and_last_sample_are_distinct_in_diagnostics(
    opening_station, caplog
):
    station = opening_station
    with caplog.at_level(logging.INFO):
        pair = _take_over(station, 2300)
    assert caplog.text.count("夹爪初始读数") == 1
    assert "左爪实测 2300 格" in caplog.text and "右爪 56.438°" in caplog.text
    assert _step(station, pair, 40)["command_count"] == 2308
    _position(station, 2306)
    assert _step(station, pair)["follower_count"] == 2306
    with pytest.raises(RuntimeError, match="控制周期超时") as error:
        _step(station, pair, 101)
    notes = " ".join(error.value.__notes__)
    assert "左爪初始 2300 格，上次实测 2306 格，最后目标 2308 格" in notes
    assert "上次温度 35°C，上次负载 0，上次限矩 200" in notes
    _check_release(station.link)


def test_actual_sample_gap_over_100_ms_still_aborts(following):
    station, pair = following
    assert _step(station, pair)["command_count"] is None
    with pytest.raises(RuntimeError, match=r"夹爪控制周期超时.*101\.0 ms"):
        _step(station, pair, 101)
    assert not pair.ready and station.link.closed
    station.robot.move_gripper_deg.assert_not_called()


def test_timely_arm_tick_skips_probe_without_refreshing_time(following):
    station, pair = following
    before = len(station.link.requests)
    station.clock.sleep(0.02)
    pair.check_before_send()
    assert len(station.link.requests) == before
    with pytest.raises(RuntimeError, match=r"采样间隔 101\.0 ms"):
        _step(station, pair, 81)
    station.robot.move_gripper_deg.assert_not_called()


@pytest.mark.parametrize(
    ("fault", "reason"), [("lock", "失锁"), ("stale", "反馈过期"), ("goal", "改写")]
)
def test_intermediate_tick_cannot_skip_faults(following, fault, reason):
    station, pair = following
    if fault == "lock":
        station.robot.locked = False
    elif fault == "stale":
        station.robot.delay = 0.11
    else:
        station.link.set_word(42, 2698)
    with pytest.raises(RuntimeError, match=reason):
        _step(station, pair)
    assert not pair.ready and station.link.closed
    assert station.link.commands == [2699]
    station.robot.move_gripper_deg.assert_not_called()
