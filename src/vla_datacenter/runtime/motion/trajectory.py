"""双臂共用的插值计算。位置与速度均使用弧度制。"""

import math
from collections.abc import Iterator

PERIOD = 1 / 50
_HOME_SPEED = math.radians(15)
Position = tuple[float, ...]
Poses = dict[str, Position]


def smooth_step(fraction: float) -> float:
    # 五次插值，两端速度和加速度均为零，导数最大值为 1.875。
    u = max(0.0, min(1.0, fraction))
    return u**3 * (10 + u * (6 * u - 15))


def home_progress(distance: float) -> Iterator[float]:
    """先平滑加速、长行程匀速、再对称减速。双臂使用同一进度。"""
    # 速度曲线 3u²-2u³ 的峰值导数为 1.5。加速度上限取 1 rad/s²。
    ramp = min(1.5 * _HOME_SPEED, math.sqrt(1.5 * distance))
    duration = max(2 * ramp, ramp + distance / _HOME_SPEED)
    count = math.ceil(duration / PERIOD)
    # 取整只延长时间。积分速度得到位置，首尾速度和加速度均为 0。
    for i in range(1, count + 1):
        t = duration * min(i, count - i) / count
        if t < ramp:
            u = t / ramp
            travel = ramp * u**3 * (1 - u / 2)
        else:
            travel = t - ramp / 2
        progress = travel / (duration - ramp)
        yield progress if i * 2 <= count else 1 - progress


def interpolate(origin: Poses, goal: Position, progress: float) -> Poses:
    """两臂分别从各自的起点出发，以同一进度移向公共目标。"""
    return {
        side: tuple(x + (y - x) * progress for x, y in zip(q, goal, strict=True))
        for side, q in origin.items()
    }
