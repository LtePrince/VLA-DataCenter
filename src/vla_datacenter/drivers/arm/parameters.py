"""手动查询 NERO v1.11 / v1.12 的关节限制、碰撞等级及法兰参数。"""

import math
import time
from dataclasses import dataclass

_AXES = range(1, 8)
# (应答 ID, 轴号) -> (查询 ID, 固定载荷)。0x477 同时支持写入，严格限定为
# SDK 的两种查询包，设置、周期反馈和负载使能位均为 0，负载值 03 表示无效。
_QUERIES = {
    **{
        (reply, axis): (0x472, bytes([axis, kind]) + bytes(6))
        for axis in _AXES
        for kind, reply in ((1, 0x473), (2, 0x47C))
    },
    (0x478, None): (0x477, bytes.fromhex("01 00 00 00 03 00 00 00")),
    (0x47B, None): (0x477, bytes.fromhex("02 00 00 00 03 00 00 00")),
}


class ParameterUnavailable(RuntimeError):
    """无法取得任何有效的电机参数。"""


@dataclass(frozen=True)
class JointLimits:
    index: int
    max_angle_deg: float | None
    min_angle_deg: float | None
    max_velocity_rad_s: float | None
    max_acceleration_rad_s2: float | None
    collision_level: int | None


@dataclass(frozen=True)
class FlangeLimits:
    linear_velocity_m_s: float | None
    angular_velocity_rad_s: float | None
    linear_acceleration_m_s2: float | None
    angular_acceleration_rad_s2: float | None


@dataclass(frozen=True)
class MotorParameters:
    timestamp: float
    joints: list[JointLimits]
    flange: FlangeLimits


def _collect(bus, pending, replies, deadline):
    while pending and (remaining := deadline - time.monotonic()) > 0:
        frame = bus.recv(timeout=remaining)
        if frame is None:
            break
        if (
            not frame.is_rx
            or frame.is_remote_frame
            or frame.is_error_frame
            or frame.is_extended_id
            or frame.is_fd
            or frame.dlc != 8
            or len(frame.data) != 8
        ):
            continue
        identifier = frame.arbitration_id
        axis = frame.data[0] if identifier in (0x473, 0x47C) else None
        key = (identifier, axis)
        if key not in pending or not pending[key] <= frame.timestamp <= time.time():
            continue
        if identifier == 0x47B and max(frame.data[:7]) > 8:
            continue
        replies[key] = frame
        del pending[key]


def _query(bus):
    from can import Message

    pending = {}
    replies = {}
    deadline = time.monotonic() + 1.0
    # 逐条查询，避免一次性挤占发送队列。允许前一条查询的迟到应答。
    for key, (identifier, data) in _QUERIES.items():
        if (remaining := deadline - time.monotonic()) <= 0:
            break
        frame = Message(arbitration_id=identifier, data=data, is_extended_id=False)
        pending[key] = time.time()
        bus.send(frame, timeout=min(remaining, 0.01))
        _collect(bus, pending, replies, min(deadline, time.monotonic() + 0.04))
    _collect(bus, pending, replies, deadline)
    if not replies:
        raise ParameterUnavailable("未收到机械臂的电机参数应答")
    return replies


def _decode(parser, replies) -> MotorParameters:
    for frame in replies.values():
        parser.parse_packet(frame)
    joints = []
    for axis in _AXES:
        limits = acc = level = None
        if (0x473, axis) in replies:
            limits = parser.motor_angle_limit_max_spd.msg.joints[axis - 1]
        if (0x47C, axis) in replies:
            acc = parser.motor_max_acc_limit.msg.joints[axis - 1].max_joint_acc
        if (0x47B, None) in replies:
            level = getattr(parser.crash_protection_rating.msg, f"joint_{axis}")
        joints.append(
            JointLimits(
                index=axis,
                max_angle_deg=round(math.degrees(limits.max_angle_limit), 1)
                if limits
                else None,
                min_angle_deg=round(math.degrees(limits.min_angle_limit), 1)
                if limits
                else None,
                max_velocity_rad_s=limits.max_joint_spd if limits else None,
                max_acceleration_rad_s2=acc,
                collision_level=level,
            )
        )
    end = parser.end_vel_acc_param.msg if (0x478, None) in replies else None
    return MotorParameters(
        timestamp=max(frame.timestamp for frame in replies.values()),
        joints=joints,
        flange=FlangeLimits(
            linear_velocity_m_s=end.end_max_linear_vel if end else None,
            angular_velocity_rad_s=end.end_max_angular_vel if end else None,
            linear_acceleration_m_s2=end.end_max_linear_acc if end else None,
            angular_acceleration_rad_s2=end.end_max_angular_acc if end else None,
        ),
    )


def read_parameters(channel: str) -> MotorParameters:
    """仅发送固定参数查询，不创建控制实例或申请机械臂控制锁。"""
    try:
        import can
        from pyAgxArm.protocols.can_protocol.drivers.nero.versions.v111.parser import (
            Parser,
        )
        from pyAgxArm.utiles.fps import FPSManager
    except ImportError as exc:
        raise ParameterUnavailable("请安装 UMI 版 pyAgxArm 和 python-can") from exc

    parser = Parser(FPSManager())
    try:
        with can.Bus(
            interface="socketcan",
            channel=channel,
            ignore_config=True,
            can_filters=[
                {"can_id": key, "can_mask": 0x7FF, "extended": False}
                for key in {reply for reply, _ in _QUERIES}
            ],
        ) as bus:
            replies = _query(bus)
    except (OSError, can.CanError, NotImplementedError) as exc:
        raise ParameterUnavailable(f"{channel} 参数查询失败") from exc
    return _decode(parser, replies)
