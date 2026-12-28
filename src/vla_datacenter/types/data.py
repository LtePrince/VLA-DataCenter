"""采集清单、商品标签和数据管理视图。"""

from dataclasses import dataclass
from typing import Literal

from pydantic import BaseModel, ConfigDict, Field, field_validator


class ProductTag(BaseModel):
    """在采集开始时确定的商品编号和名称。"""

    model_config = ConfigDict(extra="forbid", strict=True, frozen=True)
    id: str = Field(pattern=r"^[A-Za-z0-9_-]{1,64}$")
    name: str = Field(min_length=1, max_length=80, pattern=r"^[^\x00-\x1f\x7f-\x9f]+$")

    @field_validator("name")
    @classmethod
    def validate_name(cls, value: str) -> str:
        if value != value.strip():
            raise ValueError("商品名称首尾不能有空白字符")
        return value


class RecordingManifest(BaseModel):
    """只解析数据管理用到的字段，保留磁盘上原始清单。"""

    model_config = ConfigDict(strict=True)
    format: Literal[1]
    session: str
    status: Literal["complete", "incomplete", "recording"]
    started_ns: int = Field(ge=0, lt=2**63)
    ended_ns: int | None = Field(ge=0, lt=2**63)
    samples: int = Field(ge=0)
    error: str | None = None
    product: ProductTag | None = None


@dataclass(frozen=True, slots=True)
class RecordingInfo:
    session_id: str
    status: Literal["complete", "incomplete", "recording", "saving", "abnormal"]
    started_ns: int | None
    ended_ns: int | None
    duration_s: float | None
    samples: int | None
    size_bytes: int
    error: str | None
    downloading: bool
    can_download: bool
    can_delete: bool
    can_edit_product: bool
    product: ProductTag | None
    config: dict | None = None


Camera = Literal["wrist", "gemini", "depth"]


@dataclass(frozen=True, slots=True)
class PlaybackFrame:
    at_ms: float
    wrist: str | None
    gemini: str | None
    depth: str | None


@dataclass(frozen=True, slots=True)
class Playback:
    session_id: str
    duration_ms: float
    frames: list[PlaybackFrame]


@dataclass(frozen=True, slots=True)
class DiskUsage:
    total_bytes: int
    used_bytes: int
    free_bytes: int


@dataclass(frozen=True, slots=True)
class RecordingList:
    recordings: list[RecordingInfo]
    disk: DiskUsage
