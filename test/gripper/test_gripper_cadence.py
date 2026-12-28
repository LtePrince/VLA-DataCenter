"""只允许新手柄帧改变意图，慢串口不在双臂循环中执行。"""

import time
from threading import Event, current_thread, main_thread
from types import SimpleNamespace

import pytest

from vla_datacenter.runtime.gripper import pair as grippers

from .test_gripper_2080 import _DISABLE, _GRIP, _GRIP_GOAL, _OPEN, _OPEN_GOAL, _until
from .test_gripper_2080 import station as station


def test_duplicate_frame_never_replays_an_action(station):
    pair = station.connect()
    _until(pair, lambda s: pair.ready)
    frame = SimpleNamespace(msg=station.msg, timestamp=time.time())
    station.sdk.get_gripper_status.side_effect = lambda: frame
    station.msg.value = 18
    assert pair.step()["grip_requested"]
    springs = station.sdk.move_gripper_deg.call_count
    _until(pair, lambda s: s["follower_goal"] == _GRIP_GOAL)
    assert station.sdk.move_gripper_deg.call_count == springs
    assert station.port.writes.count(_GRIP) == 1
    station.msg.value = 50
    with pytest.raises(RuntimeError, match="不一致"):
        pair.step()
    assert station.port.reg[40] == 1


def test_reversed_timestamp_cannot_trigger_grip(station):
    pair = station.connect()
    sample = _until(pair, lambda s: pair.ready)
    station.sdk.get_gripper_status.side_effect = lambda: SimpleNamespace(
        msg=station.msg, timestamp=sample["master_timestamp"] - 0.001
    )
    station.msg.value = 12
    with pytest.raises(RuntimeError, match="倒退"):
        pair.step()
    assert _GRIP not in station.port.writes


def test_pre_send_check_does_not_refresh_sample_time(station):
    pair = station.connect()
    _until(pair, lambda s: pair.ready)
    pair.check_before_send()
    station.clock.now += 0.101
    with pytest.raises(RuntimeError, match="采样间隔"):
        pair.check_before_send()
    assert not pair.ready and not station.port.is_open


def test_newer_release_supersedes_press_before_worker_writes(station):
    entered, resume = Event(), Event()

    def check():
        if current_thread() is not main_thread() and station.msg.value == 18:
            entered.set()
            assert resume.wait(1)

    pair = grippers.create_gripper_pair(station.sdk, check)
    station.pair = pair
    pair.open()
    _until(pair, lambda s: pair.ready)
    try:
        station.msg.value = 18
        assert pair.step()["grip_requested"]
        assert entered.wait(1)
        station.msg.value = 40
        assert not pair.step()["grip_requested"]
    finally:
        resume.set()
    stamp = time.time()
    _until(pair, lambda s: s["follower_timestamp"] > stamp)
    assert _GRIP not in station.port.writes


def test_hold_until_strictly_over_one_second_and_cancel_on_press(station):
    pair = station.connect()
    _until(pair, lambda _: pair.ready)
    station.msg.value = 18
    _until(pair, lambda s: s["follower_load"] == 200)
    writes = station.port.writes.copy()
    # 用整数个 1/16 秒验证恰好 1 秒的边界，期间保持手柄反馈。
    clock = station.clock
    clock.period = 0
    for attempt in range(2):
        station.msg.value = 24.26
        start = clock.now
        for tick in range(17):
            clock.now = start + tick / 16
            sample = pair.step()
            assert pair.ready and sample["release_pending"]
            assert sample["grip_requested"] is False
            assert sample["follower_phase"] == "holding"
            assert sample["follower_enabled"]
            assert sample["command_count"] is None
            assert station.port.writes == writes
            station.msg.value = 22  # 回差区仍保持松手状态。
        if attempt == 0:
            station.msg.value = 19.5
            clock.now += 0.01
            sample = pair.step()
            assert sample["grip_requested"] and not sample["release_pending"]
            assert station.port.writes == writes
    clock.now += 0.001
    assert not pair.step()["release_pending"]
    _until(pair, lambda s: s["follower_count"] == _OPEN_GOAL)
    assert pair.ready and station.port.writes == [*writes, _DISABLE, _OPEN]


def test_stalled_hand_feedback_cannot_finish_delay(station):
    pair = station.connect()
    _until(pair, lambda _: pair.ready)
    station.msg.value = 18
    _until(pair, lambda s: s["follower_goal"] == _GRIP_GOAL)
    station.msg.value = 30
    assert pair.step()["release_pending"]
    before = station.port.writes.copy()
    station.clock.now += 4
    with pytest.raises(RuntimeError, match="超时"):
        pair.step()
    assert station.port.reg[40] == 1 and station.port.writes == before


def test_duplicate_release_frame_cannot_fire_timer(station):
    pair = station.connect()
    _until(pair, lambda _: pair.ready)
    station.msg.value = 18
    _until(pair, lambda s: s["follower_goal"] == _GRIP_GOAL)
    station.msg.value = 30
    clock = station.clock
    clock.period = 0
    start = clock.now
    for tick in range(17):
        clock.now = start + tick / 16
        sample = pair.step()
    assert sample["release_pending"]
    frame = SimpleNamespace(msg=station.msg, timestamp=sample["master_timestamp"])
    fresh = station.sdk.get_gripper_status.side_effect
    station.sdk.get_gripper_status.side_effect = lambda: frame
    clock.now += 0.01
    assert pair.step()["release_pending"]
    assert station.port.reg[40] == 1 and _DISABLE not in station.port.writes
    station.sdk.get_gripper_status.side_effect = fresh
    assert not pair.step()["release_pending"]
    _until(pair, lambda s: s["follower_count"] == _OPEN_GOAL)
