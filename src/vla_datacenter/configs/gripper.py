"""独立夹爪配置及标定。未配置时不接入任一夹爪。"""

import os
import stat
from pathlib import Path
from typing import Literal, Self

from pydantic import BaseModel, ConfigDict, Field, model_validator

from .st3215gripper import ST3215GripperConfig

REST_TOLERANCE_DEG = 1.0
_CALIBRATION_CONFIG = ConfigDict(
    frozen=True, strict=True, extra="forbid", allow_inf_nan=False
)


class Calibration(BaseModel):
    model_config = _CALIBRATION_CONFIG
    master_closed_deg: float = Field(ge=5)
    master_open_deg: float = Field(le=100)
    # 仅接受该次标定对应的使能/归零状态，归零位变化后必须重新核对。
    master_homed: bool = True
    # 允许已标定的闭合端小幅过行程，不允许跨过角度回绕区。
    master_min_deg: float | None = Field(default=None, ge=4)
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


class MasterSpring(BaseModel):
    model_config = _CALIBRATION_CONFIG
    command_deg: float = Field(ge=5, le=95)
    rest_deg: float = Field(ge=5, le=95)
    force_n: float = Field(gt=0, le=0.3)


class Trigger(BaseModel):
    """右爪按下即夹持，松开超过指定时间再张开，两阈值之间保持手柄状态。"""

    model_config = _CALIBRATION_CONFIG
    press_deg: float
    release_deg: float
    release_delay_s: float = Field(default=3.0, ge=0)


class GripperConfig(BaseModel):
    model_config = _CALIBRATION_CONFIG
    mode: Literal["observe", "follow"]
    port: str = Field(pattern=r"^/dev/serial/by-id/usb-[A-Za-z0-9_.:+-]+$")
    servo_id: int = Field(ge=1, le=253)
    calibration: Calibration | None = None
    manage_follower: bool = False
    open_on_start: bool = False
    master_spring: MasterSpring | None = None
    trigger: Trigger | None = None
    speed: int = Field(default=200, ge=1, le=32767)
    acceleration: int = Field(default=10, ge=1, le=254)

    @model_validator(mode="after")
    def validate_mode(self) -> Self:
        cal, spring, trigger = self.calibration, self.master_spring, self.trigger
        if self.mode == "observe":
            if self.manage_follower or self.open_on_start or spring or trigger:
                raise ValueError("观察模式不允许控制夹爪")
            return self

        if not (
            self.manage_follower and self.open_on_start and cal and spring and trigger
        ):
            raise ValueError("跟随模式需要托管左爪、启动张开、标定、右爪回弹和触发阈值")
        if not cal.master_closed_deg < spring.rest_deg < cal.master_open_deg:
            raise ValueError("右夹爪回弹点须在示教角度范围内")
        if not 0 <= spring.command_deg - spring.rest_deg <= 12:
            raise ValueError("右夹爪回弹指令与实测开度不符")
        if not (
            cal.master_closed_deg
            <= trigger.press_deg
            < trigger.release_deg
            <= spring.rest_deg - REST_TOLERANCE_DEG
        ):
            raise ValueError("按压和松开阈值须依次位于右爪闭合点与回弹容差下限之间")
        return self

    def servo_config(self) -> ST3215GripperConfig:
        """每次创建独立的左爪配置。未标定的观察模式只读取原始计数。"""
        cal = self.calibration
        return ST3215GripperConfig(
            closed_count=cal.closed_count if cal else 0,
            open_count=cal.open_count if cal else 4095,
            speed=self.speed,
            acceleration=self.acceleration,
            torque_limit=cal.max_torque_pct * 10 if cal else 0,
        )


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
