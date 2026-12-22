"""独立夹爪配置及标定。未配置时不接入任一夹爪。"""

import math
import os
import stat
from pathlib import Path
from typing import Literal, Self

from pydantic import BaseModel, ConfigDict, Field, model_validator

REST_TOLERANCE_DEG = 1.0


class Calibration(BaseModel):
    model_config = ConfigDict(
        frozen=True, strict=True, extra="forbid", allow_inf_nan=False
    )
    master_closed_deg: float = Field(ge=5)
    master_open_deg: float = Field(le=100)
    # 仅接受该次标定对应的使能/归零状态，归零位变化后必须重新核对。
    master_homed: bool = True
    # 允许已标定的闭合端小幅过行程，不允许跨过角度回绕区。
    master_min_deg: float | None = Field(default=None, ge=4)
    # 示教夹爪的空行程。只修正映射曲线，目标仍受物理行程约束。
    master_travel_offset_mm: float = Field(default=0, ge=0, le=25)
    closed_count: int = Field(ge=0)
    open_count: int = Field(le=4095)
    open_mm: float = Field(ge=100, le=200)
    offset_raw: int = Field(ge=0, le=4095)
    max_torque_pct: int = Field(ge=1, le=20)
    min_voltage_v: float = Field(ge=5)
    max_voltage_v: float = Field(le=13)

    @model_validator(mode="after")
    def validate_span(self) -> Self:
        if (
            self.master_open_deg - self.master_closed_deg < 20
            or (
                self.master_min_deg is not None
                and self.master_min_deg > self.master_closed_deg
            )
            or not 600 <= self.open_count - self.closed_count <= 1300
            or self.min_voltage_v >= self.max_voltage_v
        ):
            raise ValueError("夹爪标定范围不符")
        return self

    def width(self, count: int) -> float:
        return (
            self.open_mm
            * (count - self.closed_count)
            / (self.open_count - self.closed_count)
        )

    @property
    def follow_limits(self) -> tuple[int, int]:
        """常规开合保留两端各 5 mm，向内取整到可写的编码器计数。"""
        margin = math.ceil(5 * (self.open_count - self.closed_count) / self.open_mm)
        return self.closed_count + margin, self.open_count - margin

    @property
    def close_threshold_deg(self) -> float:
        """原映射到达 5 mm 下限的角度。"""
        fraction = (5 + self.master_travel_offset_mm) / (
            self.open_mm + self.master_travel_offset_mm
        )
        return self.master_closed_deg + fraction * (
            self.master_open_deg - self.master_closed_deg
        )

    def target(self, angle: float, *, full_open_deg: float | None = None) -> int:
        if (
            not (self.master_min_deg or self.master_closed_deg)
            <= angle
            <= self.master_open_deg
        ):
            raise RuntimeError(f"主夹爪角度 {angle:.2f}° 超出标定范围，可能发生回绕")
        span = self.open_count - self.closed_count
        if full_open_deg is None:
            fraction = (angle - self.master_closed_deg) / (
                self.master_open_deg - self.master_closed_deg
            )
            mm = fraction * (self.open_mm + self.master_travel_offset_mm)
            mm -= self.master_travel_offset_mm
        else:
            # 保留原来的闭合区，右爪松手即对应左爪的可用开度上限。
            lower = self.close_threshold_deg
            fraction = (angle - lower) / (full_open_deg - lower)
            mm = 5 + fraction * (self.open_mm - 10)
        low, high = self.follow_limits
        return min(high, max(low, self.closed_count + round(span * mm / self.open_mm)))


class MasterSpring(BaseModel):
    model_config = ConfigDict(
        frozen=True, strict=True, extra="forbid", allow_inf_nan=False
    )
    command_deg: float = Field(ge=5, le=95)
    rest_deg: float = Field(ge=5, le=95)
    force_n: float = Field(gt=0, le=0.3)


class Squeeze(BaseModel):
    """右手深捏时的额外闭合行程，可独立启用带载加力。"""

    model_config = ConfigDict(
        frozen=True, strict=True, extra="forbid", allow_inf_nan=False
    )
    full_grip_deg: float = Field(gt=0, le=100)
    torque_pct: int | None = Field(default=None, gt=20, le=40)
    min_count: int = Field(gt=0, lt=4095)
    pressure_min_count: int | None = Field(default=None, gt=0, lt=4095)
    max_contact_lead_mm: float = Field(gt=0, le=35)


class GripperConfig(BaseModel):
    model_config = ConfigDict(frozen=True, strict=True, extra="forbid")
    mode: Literal["observe", "follow"]
    port: str = Field(pattern=r"^/dev/serial/by-id/usb-[A-Za-z0-9_.:+-]+$")
    servo_id: int = Field(ge=1, le=253)
    calibration: Calibration | None = None
    manage_follower: bool = False
    position_enables_torque: bool = False
    fast_follow: bool = False
    open_on_start: bool = False
    grip_on_contact: bool = False
    squeeze: Squeeze | None = None
    master_spring: MasterSpring | None = None

    @model_validator(mode="after")
    def require_calibration(self) -> Self:
        if self.mode == "follow" and self.calibration is None:
            raise ValueError("夹爪跟随需要独立标定")
        if self.mode != "follow" and (self.manage_follower or self.master_spring):
            raise ValueError("观察模式不允许控制夹爪")
        if self.position_enables_torque and not self.manage_follower:
            raise ValueError("位置写入使能仅适用于托管左夹爪")
        if self.fast_follow and not self.manage_follower:
            raise ValueError("快速跟随仅适用于托管左夹爪")
        if self.open_on_start and not (self.fast_follow and self.master_spring):
            raise ValueError("启动张开需要托管左夹爪、快速跟随和右爪回弹")
        if self.grip_on_contact and not self.fast_follow:
            raise ValueError("接触夹持需要托管左夹爪和快速跟随")
        if self.squeeze:
            cal = self.calibration
            if not (self.grip_on_contact and self.open_on_start):
                raise ValueError("深捏夹持需要启用接触夹持和启动张开")
            if self.squeeze.torque_pct is not None and cal.max_torque_pct != 20:
                raise ValueError("启用深捏加力需要 20% 的基础限矩")
            if (
                not cal.closed_count + 10
                <= self.squeeze.min_count
                < cal.follow_limits[0]
            ):
                raise ValueError("深捏目标须在常规闭合点以内并保留至少 10 格余量")
            pressure = self.squeeze.pressure_min_count
            if pressure is not None and (
                (cal.closed_count, cal.open_count, cal.offset_raw, cal.open_mm)
                != (1921, 2722, 0, 179)
                or not 1780 <= pressure < self.squeeze.min_count
                or not self.position_enables_torque
            ):
                raise ValueError("压力目标仅适用 2080 左爪标定，最低允许 1780 格")
            if (
                not cal.master_closed_deg
                <= self.squeeze.full_grip_deg
                < cal.close_threshold_deg
            ):
                raise ValueError("深捏角度不在示教闭合区内")
        if self.master_spring:
            rest = self.master_spring.rest_deg
            if (
                not self.calibration.master_closed_deg
                < rest
                < self.calibration.master_open_deg
            ):
                raise ValueError("右夹爪回弹点须在示教角度范围内")
            if not 0 <= self.master_spring.command_deg - rest <= 12:
                raise ValueError("右夹爪回弹指令与实测开度不符")
            if self.open_on_start and (
                rest - REST_TOLERANCE_DEG - self.calibration.close_threshold_deg < 20
            ):
                raise ValueError("休止位与闭合区之间的示教行程不足")
        return self

    @property
    def boost_limit(self) -> int | None:
        if self.squeeze and self.squeeze.torque_pct is not None:
            return self.squeeze.torque_pct * 10
        return None

    @property
    def command_limits(self) -> tuple[int, int]:
        low, high = self.calibration.follow_limits
        return (self.squeeze.min_count if self.squeeze else low), high

    @property
    def contact_lead_counts(self) -> int:
        if not self.squeeze:
            return 0
        cal = self.calibration
        return math.floor(
            self.squeeze.max_contact_lead_mm
            * (cal.open_count - cal.closed_count)
            / cal.open_mm
        )

    def follow_target(self, angle: float) -> int:
        if self.calibration is None:
            raise RuntimeError("缺少夹爪标定")
        full_open = (
            self.master_spring.rest_deg - REST_TOLERANCE_DEG
            if self.open_on_start
            else None
        )
        goal = self.calibration.target(angle, full_open_deg=full_open)
        if self.squeeze and angle < self.calibration.close_threshold_deg:
            # 旧映射的末段原本都压在 5 mm，改用这段手指行程控制最后几格。
            lower, _ = self.calibration.follow_limits
            fraction = max(0, angle - self.squeeze.full_grip_deg) / (
                self.calibration.close_threshold_deg - self.squeeze.full_grip_deg
            )
            return self.squeeze.min_count + math.ceil(
                fraction * (lower - self.squeeze.min_count)
            )
        return goal


def load_gripper_config() -> GripperConfig | None:
    name = os.getenv("VLA_GRIPPER_CONFIG")
    if not name:
        return None
    path = Path(name).expanduser()
    info = path.lstat()
    if (
        not stat.S_ISREG(info.st_mode)
        or info.st_uid not in (0, os.geteuid())
        or info.st_mode & 0o022
        or info.st_size > 16384
    ):
        raise RuntimeError("夹爪配置文件或权限异常")
    return GripperConfig.model_validate_json(path.read_bytes())


def gripper_status() -> dict:
    """只解析配置，不连接设备。错误的配置不能降级成只控制手臂。"""
    try:
        config = load_gripper_config()
    except (ValueError, RuntimeError, OSError):
        return {"gripper_configured": False, "gripper_mode": "invalid"}
    return {
        "gripper_configured": config is not None,
        "gripper_mode": config.mode if config else "off",
        "gripper_managed": bool(config and config.manage_follower),
        "gripper_spring": bool(config and config.master_spring),
        "gripper_open_on_start": bool(config and config.open_on_start),
    }
