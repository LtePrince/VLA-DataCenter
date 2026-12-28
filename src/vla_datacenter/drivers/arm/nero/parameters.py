"""手动查询 NERO 的关节限制、碰撞等级及法兰参数。"""

import time

from vla_datacenter.configs import SDKProfile
from vla_datacenter.types.arm import MotorParameters
from vla_datacenter.utils.communication.can_link import CANLink
from vla_datacenter.utils.protocol.nero_protocol import PARAMETER_IDS, NeroProtocol

from ..base import ParameterUnavailable


def _collect(bus: CANLink, pending, replies, deadline):
    while pending and (remaining := deadline - time.monotonic()) > 0:
        frame = bus.recv(timeout=remaining)
        if frame is None:
            break
        key = NeroProtocol.parameter_key(frame)
        if key not in pending or not pending[key] <= frame.timestamp <= time.time():
            continue
        replies[key] = frame
        del pending[key]


def _query(bus: CANLink):
    pending = {}
    replies = {}
    deadline = time.monotonic() + 1.0
    # 逐条查询，避免一次性挤占发送队列。允许前一条查询的迟到应答。
    for key, frame in NeroProtocol.parameter_queries():
        if (remaining := deadline - time.monotonic()) <= 0:
            break
        pending[key] = time.time()
        bus.send(frame, timeout=min(remaining, 0.01))
        _collect(bus, pending, replies, min(deadline, time.monotonic() + 0.04))
    _collect(bus, pending, replies, deadline)
    if not replies:
        raise ParameterUnavailable("未收到机械臂的电机参数应答")
    return replies


def read_parameters(channel: str, sdk_profile: SDKProfile) -> MotorParameters:
    """仅发送固定参数查询，不创建控制实例或申请机械臂控制锁。"""
    try:
        protocol = NeroProtocol(sdk_profile)
        with CANLink.open(channel, PARAMETER_IDS, writable=True) as bus:
            replies = _query(bus)
    except ImportError as exc:
        raise ParameterUnavailable(
            f"请按 requirements-arm.txt 安装 pyAgxArm（{sdk_profile}）和 python-can"
        ) from exc
    except (OSError, NotImplementedError) as exc:
        raise ParameterUnavailable(f"{channel} 参数查询失败") from exc
    return protocol.decode_parameters(replies)
