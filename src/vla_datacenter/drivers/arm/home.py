"""独立管理双臂共享的 HOME 文件，完全不涉及 CAN 或运动。"""

import hashlib
import json
import os
import stat
import tempfile
from contextlib import contextmanager
from datetime import UTC, datetime
from pathlib import Path

from pydantic import BaseModel, ConfigDict, Field, field_validator

from .nero import LIMITS_DEG as NERO_LIMITS_DEG
from .nero import MARGIN_DEG

LIMITS_DEG = tuple((lo + MARGIN_DEG, hi - MARGIN_DEG) for lo, hi in NERO_LIMITS_DEG)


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
            zip(values, LIMITS_DEG, strict=True), 1
        ):
            if not low <= angle <= high or round(angle, 2) != angle:
                raise ValueError(f"J{i} 应在 {low}° 到 {high}° 之间，最多两位小数")
        return [angle or 0.0 for angle in values]  # 与 UMI 一致，-0.0 记为 0.0


class HomePoint(HomeAngles):
    name: str
    label: str


# umi/amper 的 stellar/oversea/home_versions.json，第 55–58 行。
CAMDOWN = HomePoint(
    name="camdown_20261202",
    label="相机朝下 HOME",
    home_deg=[-90.0, -63.85, 0.0, 110.23, 0.0, 0.0, 8.62],
    via_deg=[-90.0, -72.08, 0.0, 109.45, 0.0, 0.0, 17.64],
)


class HomeSnapshot(BaseModel):
    current: HomePoint
    versions: list[HomePoint]
    revision: str


def _path() -> Path:
    configured = os.getenv("VLA_HOME_FILE")
    if configured:
        return Path(configured).expanduser()
    return Path.home() / ".config" / "vla-datacenter" / "home.json"


def _point(angles: HomeAngles, name: str) -> HomePoint:
    if angles.home_deg == CAMDOWN.home_deg and angles.via_deg == CAMDOWN.via_deg:
        return CAMDOWN
    if name == CAMDOWN.name:
        raise ValueError("HOME 内容与版本不符")
    return HomePoint(
        name=name, label="自定义 HOME", home_deg=angles.home_deg, via_deg=angles.via_deg
    )


def _load(path: Path):
    try:
        info = path.lstat()
    except FileNotFoundError:
        # 首次 GET 直接使用随服务发布的参数，不创建目录或文件。
        revision = hashlib.sha256(CAMDOWN.name.encode()).hexdigest()
        default = HomeSnapshot(current=CAMDOWN, versions=[CAMDOWN], revision=revision)
        return default, {}, None, 0o600
    if not stat.S_ISREG(info.st_mode) or info.st_nlink != 1 or info.st_size > 1048576:
        raise ValueError("HOME 文件异常")
    raw = path.read_bytes()
    data = json.loads(raw)
    if not isinstance(data, dict):
        raise ValueError("HOME 文件格式错误")
    # 也拒绝配置其他字段中的非有限数，避免写回非法 JSON。
    json.dumps(data, allow_nan=False)
    angles = HomeAngles(home_deg=data.get("home_deg"), via_deg=data.get("via_deg"))
    current = _point(angles, data.get("home_version", "custom"))
    revision = hashlib.sha256(raw).hexdigest()
    snapshot = HomeSnapshot(current=current, versions=[CAMDOWN], revision=revision)
    return snapshot, data, raw, stat.S_IMODE(info.st_mode)


def read_home() -> HomeSnapshot:
    return _load(_path())[0]


@contextmanager
def edit_home():
    """锁定配置目录，多个服务进程之间也能串行化，避免替换后丢锁。"""
    import fcntl

    path = _path()
    path.parent.mkdir(mode=0o700, exist_ok=True, parents=True)
    fd = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
    try:
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise HomeConflict("已有 HOME 设置正在保存") from exc
        yield
    finally:
        os.close(fd)


def _encode(data: dict) -> bytes:
    return json.dumps(data, ensure_ascii=False, indent=1, allow_nan=False).encode()


def _install(path: Path, raw: bytes, *, mode=0o600, expected=None) -> None:
    """同目录先写临时文件。备份与版本文件只允许新建。"""
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as tmp:
        temp = Path(tmp.name)
        try:
            os.fchmod(tmp.fileno(), mode)
            tmp.write(raw)
            tmp.flush()
            os.fsync(tmp.fileno())
            if expected is None:
                os.link(temp, path)
            else:
                # 再次核对，防止读状态、做备份期间被外部工具改过。
                if _load(path)[0].revision != expected:
                    raise HomeConflict("HOME 已变更，请刷新后重试")
                os.replace(temp, path)
        finally:
            temp.unlink(missing_ok=True)
    fd = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def save_home(angles: HomeAngles, revision: str) -> HomeSnapshot:
    path = _path()
    current, data, raw, mode = _load(path)
    if current.revision != revision:
        raise HomeConflict("HOME 已变更，请刷新后重试")
    now = datetime.now(UTC)
    stamp = now.strftime("%Y%m%d_%H%M%S_%f")
    point = _point(angles, f"manual_{stamp}")
    if raw is not None:
        backup = path.with_name(f"{path.name}.bak_datacenter_{stamp}")
        _install(backup, raw)
    if point.name != CAMDOWN.name:
        versions = path.parent / "home_versions"
        versions.mkdir(mode=0o700, exist_ok=True)
        if versions.is_symlink():
            raise ValueError("HOME 版本目录异常")
        # 兼容 UMI 的 core/home_versions.py 规范化格式与指纹。
        canonical = json.dumps(
            {"home_deg": point.home_deg, "via_deg": point.via_deg},
            sort_keys=True,
            separators=(",", ":"),
        ).encode()
        version = point.model_dump()
        version.update(
            created=now.isoformat(),
            source="VLA-DataPanel",
            approved="操作员在采集页确认配置",
            fingerprint=hashlib.sha256(canonical).hexdigest(),
        )
        _install(versions / f"{point.name}.json", _encode(version))
    data.update(
        home_deg=point.home_deg,
        via_deg=point.via_deg,
        home_version=point.name,
    )
    _install(path, _encode(data), mode=mode, expected=revision)
    return read_home()
