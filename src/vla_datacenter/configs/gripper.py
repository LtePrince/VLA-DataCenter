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
        if not self.master_closed_deg <= angle <= self.master_open_deg:
            raise RuntimeError("主夹爪角度超出标定范围，可能发生回绕")
        span = self.open_count - self.closed_count
        fraction = (angle - self.master_closed_deg) / (
            self.master_open_deg - self.master_closed_deg
        )
        margin = math.ceil(5 * span / self.open_mm)
        return self.closed_count + min(
            span - margin, max(margin, round(span * fraction))
        )


class GripperConfig(BaseModel):
    model_config = ConfigDict(frozen=True, strict=True, extra="forbid")
    mode: Literal["observe", "follow"]
    port: str = Field(pattern=r"^/dev/serial/by-id/usb-[A-Za-z0-9_.:+-]+$")
    servo_id: int = Field(ge=1, le=253)
    calibration: Calibration | None = None

    @model_validator(mode="after")
    def require_calibration(self) -> Self:
        if self.mode == "follow" and self.calibration is None:
            raise ValueError("夹爪跟随需要独立标定")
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
