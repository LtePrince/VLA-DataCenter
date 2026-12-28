"""机械臂关节、驱动反馈、快照角度组和参数。"""

from dataclasses import dataclass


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


@dataclass(frozen=True)
class AngleGroup:
    can_id: int
    group: str
    timestamp_s: float
    payload: bytes
    angles: tuple[float, ...]


@dataclass(frozen=True, slots=True)
class ArmSample:
    """运动循环使用的七轴弧度和原始反馈时间戳（Unix 秒）。"""

    angles: tuple[float, ...]
    status_time: float
    angle_times: tuple[float, ...]
    oldest_time: float
    mode_feedback: str

    @property
    def mit(self) -> bool:
        return self.mode_feedback == "MOVE_MIT"


@dataclass(frozen=True, slots=True)
class ArmState:
    """同一轮 SDK 控制反馈，保留控制来源、到位标记和每轴使能状态。"""

    sample: ArmSample
    control_mode: int
    motion_status: int
    enabled: tuple[bool, ...]
    arm_status: int
    teach_status: int
    error_code: int
