"""按模拟单调时钟检查回放节拍，不依赖操作系统调度精度。"""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from vla_datacenter.runtime.motion import replay, trajectory
from vla_datacenter.utils.storage import ReplayFrame

from ..conftest import Clock


def test_fifty_direct_commands_per_second_including_stationary_frames(monkeypatch):
    clock = Clock()
    monkeypatch.setattr(trajectory, "time", clock)
    control, gripper = Mock(), Mock()
    sent, targets = [], []
    control.command_starts = (clock.now - 0.02,)

    def send(target):
        sent.append(clock.now)
        targets.append(target)
        clock.sleep(0.003)

    control.drive.side_effect = send
    origin = clock.now
    frames = tuple(ReplayFrame((i // 2 / 1000,) * 7, i % 2) for i in range(101))

    def wait(delay):
        # 每次等待多花 0.2 ms，固定节拍不应累积这段误差。
        if delay:
            clock.sleep(delay + 0.0002)

    stop = SimpleNamespace(wait=wait, is_set=lambda: False)
    job = replay.ReplayStatus()
    replay._stream(control, gripper, frames, stop, job)
    assert sent[0] == origin
    assert sent[1:] == pytest.approx(
        [origin + i / 50 + 0.0002 for i in range(1, 101)], abs=1e-8
    )
    assert job.sent == len(frames)
    assert targets == [{"left": frame.angles} for frame in frames]
    assert [c.args[0] for c in gripper.set_target.call_args_list] == [
        f.opening for f in frames
    ]
    gripper.wait_for_target.assert_called_once_with()


def test_missed_tick_does_not_skip_or_burst(monkeypatch):
    clock = Clock()
    monkeypatch.setattr(trajectory, "time", clock)
    control, gripper = Mock(), Mock()
    control.command_starts = (clock.now - 0.02,)
    ticks = []
    origin = clock.now

    def send(_):
        ticks.append(clock.now - origin)
        if len(ticks) == 2:
            clock.sleep(0.055)

    control.drive.side_effect = send
    stop = SimpleNamespace(wait=clock.sleep, is_set=lambda: False)
    frames = (ReplayFrame((0.0,) * 7, 1),) * 4
    replay._stream(control, gripper, frames, stop, replay.ReplayStatus())
    assert ticks == pytest.approx([0, 0.020, 0.075, 0.095])
