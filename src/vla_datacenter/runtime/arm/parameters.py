"""限制同一只臂的手动查询频率，与机械臂控制权无关。"""

from dataclasses import dataclass
from threading import Lock
from time import monotonic
from typing import get_args

from vla_datacenter.configs import ArmConfig, Side
from vla_datacenter.drivers.arm.nero.parameters import read_parameters
from vla_datacenter.types.arm import MotorParameters

# 与 SDK 默认查询间隔一致。仅在本服务进程内协调，绝不排队补发。
_MIN_INTERVAL = 1.0
_readers = {side: Lock() for side in get_args(Side)}
_next_query: dict[Side, float] = {}


class QueryBusy(RuntimeError):
    """同侧正在读取或距上一次查询过近。"""


@dataclass(frozen=True)
class ParameterSnapshot(MotorParameters):
    side: Side
    channel: str


def query_parameters(side: Side, *, config: ArmConfig) -> ParameterSnapshot:
    guard = _readers[side]
    if not guard.acquire(blocking=False):
        raise QueryBusy("正在读取该机械臂的电机参数")
    try:
        now = monotonic()
        if now < _next_query.get(side, 0):
            raise QueryBusy("刷新过于频繁，请稍后再试")
        _next_query[side] = now + _MIN_INTERVAL
        parameters = read_parameters(config.channel, config.sdk_profile)
        return ParameterSnapshot(**vars(parameters), side=side, channel=config.channel)
    finally:
        guard.release()
