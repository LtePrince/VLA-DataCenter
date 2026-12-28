"""NERO 标准 CAN 报文的编码、校验与 SDK 解析。每次采样单独使用一个解析器。"""

import math

from vla_datacenter.configs import SDKProfile
from vla_datacenter.types.arm import (
    AngleGroup,
    DriverFlags,
    Feedback,
    FlangeLimits,
    Joint,
    JointLimits,
    MotorParameters,
)
from vla_datacenter.types.nero import FIRMWARE, JOINT_GROUPS, ControlMode, MotionStatus
from vla_datacenter.utils.communication.can_link import is_standard_frame

FIRMWARE_ID = 0x4AF
STATUS_ID = 0x2A1
ANGLE_GROUPS = dict(zip((0x2A5, 0x2A6, 0x2A7, 0x2A9), JOINT_GROUPS, strict=True))
_FLANGE_POSE = {0x2A2, 0x2A3, 0x2A4}
FEEDBACK_IDS = {
    *ANGLE_GROUPS,
    *_FLANGE_POSE,
    STATUS_ID,
    *range(0x251, 0x258),
    *range(0x261, 0x268),
}
SOURCES = {
    source.name: source.value
    for source in (ControlMode.CAN_CTRL, ControlMode.ETHERNET_CONTROL_MODE)
}
MODES = {"MOVE_J": (0x01, 0x00), "MOVE_MIT": (0x06, 0xAD)}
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
PARAMETER_IDS = frozenset(reply for reply, _ in _QUERIES)


class NeroProtocolError(ValueError):
    """控制包与预期格式不符，或收到异常的模式反馈。"""


def create_parser(sdk_profile: SDKProfile):
    from pyAgxArm import AgxArmFactory, ArmModel, create_agx_arm_config
    from pyAgxArm.utiles.fps import FPSManager

    if sdk_profile not in FIRMWARE:
        raise ValueError(f"未知的 NERO 驱动配置 {sdk_profile}")
    # v120/v121 从 v112 继承解析器。仅查询驱动类，避免创建控制实例。
    config = create_agx_arm_config(robot=ArmModel.NERO, firmeware_version=sdk_profile)
    try:
        driver = AgxArmFactory.load_class(config)
    except KeyError as exc:
        raise ImportError(f"pyAgxArm 缺少 NERO {sdk_profile} 驱动") from exc
    return driver._Parser(FPSManager())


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


class NeroProtocol:
    """复用指定固件的解析器，不创建控制实例，不连接总线。"""

    def __init__(self, sdk_profile: SDKProfile):
        self._parser = create_parser(sdk_profile)

    def decode_angle(self, frame) -> AngleGroup:
        """从一帧提取角度组，保留本组原始帧和接收时间。"""
        can_id = frame.arbitration_id
        name = ANGLE_GROUPS[can_id]
        self._parser.parse_packet(frame)
        msg = getattr(self._parser, name).msg
        start = JOINT_GROUPS.index(name) * 2 + 1
        angles = tuple(
            getattr(msg, f"joint_{i}") for i in range(start, min(start + 2, 8))
        )
        return AngleGroup(can_id, name, frame.timestamp, bytes(frame.data), angles)

    def decode_feedback(self, frames) -> Feedback:
        """解析本批次反馈。调用者应先确认四组角度齐全，避免 SDK 对缺组补零。"""
        parser = self._parser
        for frame in frames.values():
            parser.parse_packet(frame)
        groups = [getattr(parser, name).msg for name in ANGLE_GROUPS.values()]
        joints = []
        for index in range(1, 8):
            position = getattr(groups[(index - 1) // 2], f"joint_{index}")
            joints.append(_decode_joint(parser, index, position))

        # 法兰位姿由三帧共同描述，按 SDK get_flange_pose 的顺序和范围整组校验。
        position_m = orientation_rad = None
        if _FLANGE_POSE.issubset(frames):
            from pyAgxArm.utiles.validator import Validator

            xy = parser.end_pose_xy.msg
            zrx = parser.end_pose_zrx.msg
            ryrz = parser.end_pose_ryrz.msg
            xyz = (xy.X_axis, xy.Y_axis, zrx.Z_axis)
            rpy = (zrx.RX_axis, ryrz.RY_axis, ryrz.RZ_axis)
            if Validator.is_pose6([*xyz, *rpy]):
                position_m, orientation_rad = xyz, rpy

        status = parser.arm_status.msg if STATUS_ID in frames else None
        return Feedback(
            timestamp=min(frames[key].timestamp for key in ANGLE_GROUPS),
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

    @staticmethod
    def parameter_queries():
        """只生成固定白名单内的参数查询，依次返回应答键和请求帧。"""
        from can import Message

        for key, (identifier, data) in _QUERIES.items():
            yield (
                key,
                Message(arbitration_id=identifier, data=data, is_extended_id=False),
            )

    @staticmethod
    def parameter_key(frame) -> tuple[int, int | None] | None:
        """识别有效应答。关节限制按轴区分，整臂参数按 ID 区分。"""
        if not frame.is_rx or not is_standard_frame(frame, 8):
            return None
        identifier = frame.arbitration_id
        if identifier == 0x47B and max(frame.data[:7]) > 8:
            return None
        axis = frame.data[0] if identifier in (0x473, 0x47C) else None
        return identifier, axis

    def decode_parameters(self, replies) -> MotorParameters:
        """只取本轮实际收到的应答，缺项保留 None。"""
        parser = self._parser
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

    def _pack(self, message, identifier: int, expected: bytes):
        frame = self._parser.pack(message)
        if (
            frame is None
            or frame.arbitration_id != identifier
            or not is_standard_frame(frame, len(expected))
            or frame.data != expected
        ):
            raise NeroProtocolError("SDK 控制指令编码异常，已取消发送")
        return frame

    def firmware_request(self):
        from pyAgxArm.protocols.can_protocol.msgs.nero.default import ArmMsgReqFirmware

        return self._pack(ArmMsgReqFirmware(), FIRMWARE_ID, b"\x01")

    def mode_request(self, source: int, mode: int, flag: int, speed_percent: int):
        # 两档驱动均使用 v111 模式报文。
        from pyAgxArm.protocols.can_protocol.msgs.nero.versions import (
            ArmMsgModeCtrlV111,
        )

        return self._pack(
            ArmMsgModeCtrlV111(
                ctrl_mode=source,
                move_mode=mode,
                move_spd_rate_ctrl=speed_percent,
                mit_mode=flag,
            ),
            0x151,
            bytes((source, mode, speed_percent, flag, 0, 0, 0, 0)),
        )

    @staticmethod
    def decode_firmware(frame) -> str:
        return f"{frame.data[6]}.{frame.data[7]:02d}"

    @staticmethod
    def decode_mode(frame) -> tuple[int, int]:
        """检查模式切换期间的状态字节，不要求关节已到位。"""
        ctrl, status, move, teach, motion, _, high, low = frame.data
        if (
            status
            or teach
            or high
            or low
            or ctrl not in SOURCES.values()
            or move not in (1, 6)
            or motion not in MotionStatus
        ):
            raise NeroProtocolError("切换期间控制器异常、处于示教或模式未知")
        return ctrl, move
