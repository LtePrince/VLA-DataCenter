"""独立夹爪配置及标定。未配置时不接入任一夹爪。"""

import math
import os
import stat
from pathlib import Path
from typing import Literal, Self

from pydantic import BaseModel, ConfigDict, Field, model_validator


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

    def target(self, angle: float) -> int:
        if (
            not (self.master_min_deg or self.master_closed_deg)
            <= angle
            <= self.master_open_deg
        ):
            raise RuntimeError(f"主夹爪角度 {angle:.2f}° 超出标定范围，可能发生回绕")
        span = self.open_count - self.closed_count
        fraction = (angle - self.master_closed_deg) / (
            self.master_open_deg - self.master_closed_deg
        )
        mm = fraction * (self.open_mm + self.master_travel_offset_mm)
        mm -= self.master_travel_offset_mm
        margin = math.ceil(5 * span / self.open_mm)
        return self.closed_count + min(
            span - margin, max(margin, round(span * mm / self.open_mm))
        )


class MasterSpring(BaseModel):
    model_config = ConfigDict(
        frozen=True, strict=True, extra="forbid", allow_inf_nan=False
    )
    command_deg: float = Field(ge=5, le=95)
    rest_deg: float = Field(ge=5, le=95)
    force_n: float = Field(gt=0, le=0.3)


class GripperConfig(BaseModel):
    model_config = ConfigDict(frozen=True, strict=True, extra="forbid")
    mode: Literal["observe", "follow"]
    port: str = Field(pattern=r"^/dev/serial/by-id/usb-[A-Za-z0-9_.:+-]+$")
    servo_id: int = Field(ge=1, le=253)
    calibration: Calibration | None = None
    manage_follower: bool = False
    position_enables_torque: bool = False
    fast_follow: bool = False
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
        return self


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
    }
