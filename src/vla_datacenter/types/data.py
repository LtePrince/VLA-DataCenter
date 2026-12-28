"""采集清单及数据管理的只读视图。"""

from dataclasses import dataclass
from typing import Literal

from pydantic import BaseModel, ConfigDict, Field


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


@dataclass(frozen=True, slots=True)
class DiskUsage:
    total_bytes: int
    used_bytes: int
    free_bytes: int


@dataclass(frozen=True, slots=True)
class RecordingList:
    recordings: list[RecordingInfo]
    disk: DiskUsage
