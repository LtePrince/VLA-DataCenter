"""双臂轨迹算法只依赖起点、终点和时间进度。"""

import math

import pytest

from vla_datacenter.runtime.motion import trajectory


@pytest.mark.parametrize("degrees", [0.11, 1, 5, 9.02, 30, 150, 305])
def test_home_profile_limits(degrees):
    distance = math.radians(degrees)
    poses = [0] + [distance * p for p in trajectory.home_progress(distance)]
    speeds = [0] + [50 * (y - x) for x, y in zip(poses, poses[1:])] + [0]
    assert poses[-1] == distance
    assert min(speeds) >= 0 and max(speeds) <= math.radians(15) + 1e-12
    assert max(50 * abs(y - x) for x, y in zip(speeds, speeds[1:])) <= 1
    if degrees == 30:
        assert len(poses) - 1 <= 120  # 单段 2.4 s，尚未加到位复核


def test_zero_distance_needs_no_motion():
    assert list(trajectory.home_progress(0.0)) == []


def test_interpolate_uses_same_progress_from_each_arms_own_position():
    origin = {"left": (0.0,) * 7, "right": (0.75,) * 7}
    goal = (0.5,) * 7
    assert trajectory.interpolate(origin, goal, 0) == origin
    assert trajectory.interpolate(origin, goal, 0.5) == {
        "left": (0.25,) * 7,
        "right": (0.625,) * 7,
    }
    assert trajectory.interpolate(origin, goal, 1) == dict.fromkeys(origin, goal)


def test_smooth_step_clamps_outside_transition():
    assert [trajectory.smooth_step(x) for x in (-1, 0, 0.5, 1, 2)] == [0, 0, 0.5, 1, 1]
