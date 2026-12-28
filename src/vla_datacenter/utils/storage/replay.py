"""回放前完整读取左臂轨迹，运动期间无需访问采集文件。"""

from contextlib import closing
from dataclasses import dataclass
from typing import Literal

from pydantic import AliasPath, BaseModel, ConfigDict, Field, FiniteFloat

from vla_datacenter.types.data import RecordingManifest

from .storage import Storage


@dataclass(frozen=True, slots=True)
class ReplayFrame:
    """左臂七轴弧度和左爪二值目标，0 夹取、1 张开。"""

    angles: tuple[float, ...]
    opening: Literal[0, 1]


class _Gripper(BaseModel):
    model_config = ConfigDict(strict=True)
    mode: Literal["follow"]
    grip_requested: bool
    release_pending: bool


class _LeftSample(BaseModel):
    model_config = ConfigDict(strict=True)
    time_ns: int
    angles: tuple[FiniteFloat, ...] = Field(
        validation_alias=AliasPath("joints", "left"), min_length=7, max_length=7
    )
    gripper: _Gripper


def read_left_trajectory(storage: Storage, session_id: str) -> tuple[ReplayFrame, ...]:
    """按行读取 50 Hz 左臂轨迹和夹爪意图。保留静止帧，损坏时拒绝整条轨迹。"""
    try:
        raw = storage.read_json(session_id, "manifest.json")
        meta = RecordingManifest.model_validate(raw)
    except (ValueError, RecursionError) as exc:
        raise ValueError("关节回放的采集清单无效") from exc
    if meta.session != session_id:
        raise ValueError("采集编号与清单不一致")
    if (
        meta.status != "complete"
        or meta.error is not None
        or meta.samples == 0
        or meta.ended_ns is None
        or meta.ended_ns < meta.started_ns
    ):
        raise ValueError("关节回放需要已完整保存的非空记录")
    units = raw.get("units")
    if raw.get("target_hz") != 50:
        raise ValueError("关节回放仅支持 50 Hz 采集记录")
    if not isinstance(units, dict) or units.get("joints") != "rad":
        raise ValueError("关节回放需要弧度制（rad）采集记录")

    trajectory: list[ReplayFrame] = []
    previous = meta.started_ns - 1
    with closing(storage.lines(session_id, "samples.jsonl")) as lines:
        for index, line in enumerate(lines, start=1):
            if index > meta.samples:
                raise ValueError("实际采样数超过清单中的采样数")
            try:
                sample = _LeftSample.model_validate_json(line)
            except ValueError as exc:
                raise ValueError(
                    f"第 {index} 帧时间戳、左臂七轴角度或夹爪意图无效"
                ) from exc
            if not previous < sample.time_ns <= meta.ended_ns:
                raise ValueError(f"第 {index} 帧采样时间未递增或超出采集时间")
            previous = sample.time_ns
            grip = sample.gripper
            if grip.release_pending:
                if not trajectory or grip.grip_requested:
                    raise ValueError(f"第 {index} 帧夹爪延迟松开状态无效")
                # 等待时间已包含在采样帧内，沿用上一帧目标即可。
                opening = trajectory[-1].opening
            else:
                opening = 0 if grip.grip_requested else 1
            trajectory.append(ReplayFrame(sample.angles, opening))
    if len(trajectory) != meta.samples:
        raise ValueError("实际采样数少于清单中的采样数")
    return tuple(trajectory)
