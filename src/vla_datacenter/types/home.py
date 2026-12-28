"""双臂共享的 HOME 点、工作限位校验和配置版本。"""

from pydantic import BaseModel, ConfigDict, Field, field_validator

from vla_datacenter.types.nero import WORK_LIMITS_DEG


class HomeConflict(RuntimeError):
    """原文件已变更或当前不允许切换。"""


class HomeAngles(BaseModel):
    model_config = ConfigDict(strict=True, extra="forbid", allow_inf_nan=False)
    home_deg: list[float] = Field(min_length=7, max_length=7)
    via_deg: list[float] = Field(min_length=7, max_length=7)

    @field_validator("home_deg", "via_deg")
    @classmethod
    def check_angles(cls, values: list[float]) -> list[float]:
        for i, (angle, (low, high)) in enumerate(
            zip(values, WORK_LIMITS_DEG, strict=True), 1
        ):
            if not low <= angle <= high or round(angle, 2) != angle:
                raise ValueError(f"J{i} 应在 {low}° 到 {high}° 之间，最多两位小数")
        return [angle or 0.0 for angle in values]  # 与 UMI 一致，-0.0 记为 0.0


class HomePoint(HomeAngles):
    name: str
    label: str


class HomeSnapshot(BaseModel):
    current: HomePoint
    versions: list[HomePoint]
    revision: str
