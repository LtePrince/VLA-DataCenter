"""只接收 NERO 主动上报的 CAN 帧，按单臂配置使用 SDK 解析器。"""

import time

from vla_datacenter.configs import SDKProfile
from vla_datacenter.types.arm import Feedback
from vla_datacenter.types.nero import MAX_AGE_S
from vla_datacenter.utils.communication.can_link import CANLink, is_standard_frame
from vla_datacenter.utils.protocol.nero_protocol import (
    ANGLE_GROUPS,
    FEEDBACK_IDS,
    NeroProtocol,
)

from ..base import FeedbackUnavailable


def _receive(bus: CANLink):
    # 每次请求独立采样。低速使能帧到达较慢，最多额外等 40 ms。
    frames = {}
    deadline = time.monotonic() + MAX_AGE_S
    while (remaining := deadline - time.monotonic()) > 0:
        frame = bus.recv(timeout=remaining)
        if frame is None:
            break
        if (
            frame.arbitration_id not in FEEDBACK_IDS
            or not frame.is_rx
            or not is_standard_frame(frame, 8)
            or not 0 <= time.time() - frame.timestamp <= MAX_AGE_S
        ):
            continue
        frames[frame.arbitration_id] = frame
        if len(frames) == len(FEEDBACK_IDS):
            break
        if ANGLE_GROUPS.keys() <= frames.keys():
            deadline = min(deadline, time.monotonic() + 0.04)
    return frames


def read_feedback(channel: str, sdk_profile: SDKProfile) -> Feedback:
    """按需打开接收套接字，不创建机械臂控制实例，不获取控制锁。"""
    try:
        protocol = NeroProtocol(sdk_profile)
        with CANLink.open(channel, FEEDBACK_IDS) as bus:
            frames = _receive(bus)
    except ImportError as exc:
        raise FeedbackUnavailable(
            f"请按 requirements-arm.txt 安装 pyAgxArm（{sdk_profile}）和 python-can"
        ) from exc
    except (OSError, NotImplementedError) as exc:
        raise FeedbackUnavailable(f"{channel} 通道不可用") from exc

    now = time.time()
    fresh = {
        key: frame
        for key, frame in frames.items()
        if 0 <= now - frame.timestamp <= MAX_AGE_S
    }
    if not ANGLE_GROUPS.keys() <= fresh.keys():
        raise FeedbackUnavailable("未收到完整的七轴关节角度")
    return protocol.decode_feedback(fresh)
