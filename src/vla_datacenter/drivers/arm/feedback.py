"""只接收 NERO v1.11 / v1.12 主动上报的 CAN 帧，复用 UMI 的协议解析器。"""

import time
from dataclasses import dataclass

_ANGLES = {0x2A5: "joint_12", 0x2A6: "joint_34", 0x2A7: "joint_56", 0x2A9: "joint_7"}
_FLANGE_POSE = {0x2A2, 0x2A3, 0x2A4}
_IDS = {*_ANGLES, *_FLANGE_POSE, 0x2A1, *range(0x251, 0x258), *range(0x261, 0x268)}
_MAX_AGE = 0.15


class FeedbackUnavailable(RuntimeError):
    """无法从指定通道取得完整、新鲜的七轴角度。"""


@dataclass(frozen=True)
class DriverFlags:
    voltage_low: bool
    motor_overheat: bool
    overcurrent: bool
    driver_overheat: bool
    collision: bool
    driver_error: bool
    stall: bool


@dataclass(frozen=True)
class Joint:
    index: int
    position_rad: float
    velocity_rad_s: float | None
    torque_nm: float | None
    enabled: bool | None
    bus_voltage_v: float | None
    driver_temp_c: float | None
    motor_temp_c: float | None
    bus_current_ma: int | None
    motor_current_ma: int | None
    flags: DriverFlags | None


@dataclass(frozen=True)
class Feedback:
    timestamp: float
    joints: tuple[Joint, ...]
    position_m: tuple[float, float, float] | None
    orientation_rad: tuple[float, float, float] | None
    control_mode: str | None
    mode_feedback: str | None
    arm_status: str | None
    motion_status: str | None
    teach_status: str | None
    error_code: int | None


def _receive(bus):
    # 每次请求独立采样。低速使能帧到达较慢，最多额外等 40 ms。
    frames = {}
    deadline = time.monotonic() + _MAX_AGE
    while (remaining := deadline - time.monotonic()) > 0:
        frame = bus.recv(timeout=remaining)
        if frame is None:
            break
        if (
            frame.arbitration_id not in _IDS
            or not frame.is_rx
            or frame.is_remote_frame
            or frame.is_error_frame
            or frame.is_extended_id
            or frame.is_fd
            or frame.dlc != 8
            or len(frame.data) != 8
            or not 0 <= time.time() - frame.timestamp <= _MAX_AGE
        ):
            continue
        frames[frame.arbitration_id] = frame
        if len(frames) == len(_IDS):
            break
        if _ANGLES.keys() <= frames.keys():
            deadline = min(deadline, time.monotonic() + 0.04)
    return frames


def _decode_joint(parser, index: int, position: float) -> Joint:
    motor = getattr(parser, f"motor_state_{index}", None)
    driver = getattr(parser, f"driver_state_{index}", None)
    state = driver.msg.foc_status if driver else None
    flags = None
    if state is not None:
        flags = DriverFlags(
            voltage_low=state.voltage_too_low,
            motor_overheat=state.motor_overheating,
            overcurrent=state.driver_overcurrent,
            driver_overheat=state.driver_overheating,
            collision=state.collision_status,
            driver_error=state.driver_error_status,
            stall=state.stall_status,
        )
    # SDK 将两个独立的电流字段都解码为安培。低速帧的母线电流为无符号值。
    return Joint(
        index=index,
        position_rad=position,
        velocity_rad_s=motor.msg.velocity if motor else None,
        torque_nm=motor.msg.torque if motor else None,
        enabled=state.driver_enable_status if state is not None else None,
        bus_voltage_v=round(driver.msg.vol, 1) if driver else None,
        driver_temp_c=driver.msg.foc_temp if driver else None,
        motor_temp_c=driver.msg.motor_temp if driver else None,
        bus_current_ma=round(driver.msg.bus_current * 1000) if driver else None,
        motor_current_ma=round(motor.msg.current * 1000) if motor else None,
        flags=flags,
    )


def _decode(parser, frames) -> Feedback:
    # 聚合 get_joint_angles() 在缺组时会补零。必须先确认四组分别收齐。
    if not _ANGLES.keys() <= frames.keys():
        raise FeedbackUnavailable("未收到完整的七轴关节角度")
    for frame in frames.values():
        parser.parse_packet(frame)
    groups = [getattr(parser, name).msg for name in _ANGLES.values()]
    joints = []
    for index in range(1, 8):
        position = getattr(groups[(index - 1) // 2], f"joint_{index}")
        joints.append(_decode_joint(parser, index, position))

    # 法兰位姿由三帧共同描述，按 SDK get_flange_pose 的顺序和范围整组校验。
    position_m = orientation_rad = None
    if _FLANGE_POSE <= frames.keys():
        from pyAgxArm.utiles.validator import Validator

        xy = parser.end_pose_xy.msg
        zrx = parser.end_pose_zrx.msg
        ryrz = parser.end_pose_ryrz.msg
        xyz = (xy.X_axis, xy.Y_axis, zrx.Z_axis)
        rpy = (zrx.RX_axis, ryrz.RY_axis, ryrz.RZ_axis)
        if Validator.is_pose6([*xyz, *rpy]):
            position_m, orientation_rad = xyz, rpy

    status = parser.arm_status.msg if 0x2A1 in frames else None
    return Feedback(
        timestamp=min(frames[key].timestamp for key in _ANGLES),
        joints=tuple(joints),
        position_m=position_m,
        orientation_rad=orientation_rad,
        control_mode=status.ctrl_mode.name if status else None,
        mode_feedback=status.mode_feedback.name if status else None,
        arm_status=status.arm_status.name if status else None,
        motion_status=status.motion_status.name if status else None,
        teach_status=status.teach_status.name if status else None,
        error_code=status.err_code if status else None,
    )


def read_feedback(channel: str) -> Feedback:
    """按需打开接收套接字，不创建机械臂控制实例，不获取控制锁。"""
    try:
        import can
        from pyAgxArm.protocols.can_protocol.drivers.nero.versions.v111.parser import (
            Parser,
        )
        from pyAgxArm.utiles.fps import FPSManager
    except ImportError as exc:
        raise FeedbackUnavailable("请安装 UMI 版 pyAgxArm 和 python-can") from exc

    parser = Parser(FPSManager())
    try:
        with can.Bus(
            interface="socketcan",
            channel=channel,
            ignore_config=True,
            can_filters=[
                {"can_id": key, "can_mask": 0x7FF, "extended": False} for key in _IDS
            ],
        ) as bus:
            frames = _receive(bus)
    except (OSError, can.CanError, NotImplementedError) as exc:
        raise FeedbackUnavailable(f"{channel} 通道不可用") from exc

    now = time.time()
    fresh = {
        key: frame
        for key, frame in frames.items()
        if 0 <= now - frame.timestamp <= _MAX_AGE
    }
    return _decode(parser, fresh)
