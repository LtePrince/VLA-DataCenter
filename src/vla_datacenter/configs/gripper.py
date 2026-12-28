"""独立夹爪配置及标定。未配置时不接入任一夹爪。"""

import hashlib
import json
import os
import stat
import tempfile
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import Literal, Self

from pydantic import BaseModel, ConfigDict, Field, model_validator

from .st3215gripper import CALIBRATION_SPAN, ST3215GripperConfig

REST_TOLERANCE_DEG = 1.0
TARGET_SPEED_MM_S = 200.0
_MAX_CONFIG_BYTES = 16384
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
    open_mm: float = Field(ge=100, le=200)  # 机械全开时的指尖间距
    target_open_mm: float = Field(default=110.0, gt=0)  # 日常张开的指尖间距
    offset_raw: int = Field(ge=0, le=4095)
    max_torque_pct: int = Field(ge=1, le=20)
    min_voltage_v: float = Field(ge=5)
    max_voltage_v: float = Field(le=13)

    @model_validator(mode="after")
    def validate_span(self) -> Self:
        minimum, maximum = CALIBRATION_SPAN
        if (
            self.master_open_deg - self.master_closed_deg < 20
            or (
                self.master_min_deg is not None
                and self.master_min_deg > self.master_closed_deg
            )
            or not minimum <= self.open_count - self.closed_count <= maximum
            or self.target_open_mm > self.open_mm
            or self.min_voltage_v >= self.max_voltage_v
        ):
            raise ValueError("夹爪标定范围不符")
        return self

    def width(self, count: int) -> float:
        """按完整机械行程换算实际指尖间距，夹持过行程按 0 mm 记录。"""
        count = min(self.open_count, max(self.closed_count, count))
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
    release_delay_s: float = Field(default=1.0, ge=0)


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
    speed: int = Field(default=400, ge=1, le=32767)
    target_speed_mm_s: float = Field(default=TARGET_SPEED_MM_S, gt=0)
    acceleration: int = Field(default=20, ge=1, le=254)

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
            target_opening=cal.target_open_mm / cal.open_mm if cal else 1.0,
        )


class GripperConfigChanged(RuntimeError):
    """标定期间现场配置发生变化，禁止套用旧结果。"""


@dataclass(frozen=True, slots=True)
class GripperConfigSnapshot:
    path: Path
    config: GripperConfig
    revision: str


def _config_path() -> Path | None:
    name = os.getenv("VLA_GRIPPER_CONFIG")
    return Path(name).expanduser().absolute() if name else None


def _read_file(path: Path) -> tuple[bytes, os.stat_result]:
    # 检查和读取同一个文件描述符，拒绝符号链接和可能阻塞的管道。
    def opener(name, flags):
        return os.open(name, flags | os.O_NOFOLLOW | os.O_NONBLOCK)

    with open(path, "rb", opener=opener) as stream:
        info = os.fstat(stream.fileno())
        if (
            not stat.S_ISREG(info.st_mode)
            or info.st_uid not in (0, os.geteuid())
            or info.st_mode & 0o022
            or info.st_size > _MAX_CONFIG_BYTES
        ):
            raise RuntimeError("夹爪配置文件或权限异常")
        raw = stream.read(_MAX_CONFIG_BYTES + 1)
    if len(raw) > _MAX_CONFIG_BYTES:
        raise RuntimeError("夹爪配置文件过大")
    return raw, info


def _revision(path: Path, raw: bytes) -> str:
    return hashlib.sha256(os.fsencode(path) + b"\0" + raw).hexdigest()


def _snapshot(path: Path, raw: bytes) -> GripperConfigSnapshot:
    return GripperConfigSnapshot(
        path, GripperConfig.model_validate_json(raw), _revision(path, raw)
    )


def read_gripper_config_snapshot() -> GripperConfigSnapshot | None:
    """读取标定所用的现场配置，版本同时绑定文件路径和原始内容。"""
    path = _config_path()
    if path is None:
        return None
    raw, _ = _read_file(path)
    return _snapshot(path, raw)


def load_gripper_config() -> GripperConfig | None:
    snapshot = read_gripper_config_snapshot()
    return snapshot.config if snapshot else None


def _unchanged(snapshot: GripperConfigSnapshot) -> tuple[bytes, os.stat_result]:
    if _config_path() != snapshot.path:
        raise GripperConfigChanged("夹爪配置路径已变更，请重新标定")
    try:
        raw, info = _read_file(snapshot.path)
    except FileNotFoundError as exc:
        raise GripperConfigChanged("夹爪配置文件已移除，请重新标定") from exc
    if _revision(snapshot.path, raw) != snapshot.revision:
        raise GripperConfigChanged("夹爪配置已变更，请重新标定")
    return raw, info


def save_gripper_calibration(
    snapshot: GripperConfigSnapshot,
    *,
    closed_count: int,
    open_count: int,
    offset_raw: int,
) -> GripperConfigSnapshot:
    """只写回左爪两端和零点偏移，现场文件省略的默认项仍然省略。"""

    def update(data: dict) -> None:
        if not data.get("calibration"):
            raise ValueError("未配置夹爪标定参数")
        data["calibration"].update(
            closed_count=closed_count, open_count=open_count, offset_raw=offset_raw
        )

    return _save_config(snapshot, update)


def save_gripper_speed(
    snapshot: GripperConfigSnapshot, *, speed: int
) -> GripperConfigSnapshot:
    """只写回校正后的舵机速度上限原值。"""
    return _save_config(snapshot, lambda data: data.update(speed=speed))


def _save_config(
    snapshot: GripperConfigSnapshot, update: Callable[[dict], None]
) -> GripperConfigSnapshot:
    """在原文件内容上修改指定字段，验证完整配置后原子替换。"""
    import fcntl

    path = snapshot.path
    # 与 HOME 配置一样锁住目录，原子替换文件后仍能维持写入互斥。
    directory = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
    try:
        try:
            fcntl.flock(directory, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise GripperConfigChanged("配置正在保存，请稍后重试") from exc
        raw, info = _unchanged(snapshot)
        if not os.access(path, os.W_OK):
            raise PermissionError("夹爪配置文件不可写")
        data = json.loads(raw)
        update(data)
        encoded = (
            json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
        ).encode()
        if len(encoded) > _MAX_CONFIG_BYTES:
            raise ValueError("夹爪配置文件过大")
        saved = _snapshot(path, encoded)
        with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as tmp:
            temp = Path(tmp.name)
            try:
                os.fchown(tmp.fileno(), info.st_uid, info.st_gid)
                os.fchmod(tmp.fileno(), info.st_mode & 0o777)
                tmp.write(encoded)
                tmp.flush()
                os.fsync(tmp.fileno())
                _, latest = _unchanged(snapshot)
                if (
                    not os.path.samestat(info, latest)
                    or info.st_ctime_ns != latest.st_ctime_ns
                ):
                    raise GripperConfigChanged("写入期间夹爪配置已变更，请重新标定")
                os.replace(temp, path)
            finally:
                temp.unlink(missing_ok=True)
        os.fsync(directory)
        return saved
    finally:
        os.close(directory)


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
