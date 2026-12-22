"""右侧 NERO 夹爪被动读数，左侧 ST3215 可选的低速位置跟随。"""

import math
import os
import stat
import time
from collections.abc import Callable
from pathlib import Path
from typing import Literal, Self

from pydantic import BaseModel, ConfigDict, Field, model_validator

from .st3215 import ST3215, ServoState

_PERIOD = 0.035  # 在 50 Hz 运动线程中每两轮采样一次
_STALE = 0.1
_SETTLE = 5.0  # 双臂柔顺过渡期间只观察对位
_DELTA = 3  # 每个目标最多移动三个编码器计数


class Calibration(BaseModel):
    model_config = ConfigDict(strict=True, extra="forbid", allow_inf_nan=False)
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


class Config(BaseModel):
    model_config = ConfigDict(strict=True, extra="forbid")
    mode: Literal["observe", "follow"]
    port: str = Field(pattern=r"^/dev/serial/by-id/usb-[A-Za-z0-9_.:+-]+$")
    servo_id: int = Field(ge=1, le=253)
    calibration: Calibration | None = None

    @model_validator(mode="after")
    def require_calibration(self) -> Self:
        if self.mode == "follow" and self.calibration is None:
            raise ValueError("夹爪跟随需要独立标定")
        return self


def _configuration() -> Config | None:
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
    return Config.model_validate_json(path.read_bytes())


def create_gripper(right_sdk_robot, check: Callable[[], None]):
    config = _configuration()
    if config is None:
        return None
    return Gripper(right_sdk_robot, check, config)


class Gripper:
    def __init__(self, robot, check: Callable[[], None], config: Config):
        self._config = config
        self._robot = robot
        self._verify = check
        self._master = None
        self._servo = None
        self._snapshot: dict = {}
        self._started = None
        self._last = 0.0
        self._goal = self._aligned_target = None

    def _check(self):
        if self._verify() is False:
            raise RuntimeError("双臂控制权丢失")
        if not self._robot.is_connected() or self._robot.has_comm_error():
            raise RuntimeError("主夹爪 CAN 连接异常")

    def open(self) -> None:
        if self._servo is not None:
            raise RuntimeError("夹爪已经打开")
        self._check()
        if self._config != _configuration():
            raise RuntimeError("夹爪配置已变更，请重新连接双臂")
        if self._master is None:
            # 同一 SDK 连接仅允许注册一次末端解析器，后续复用。
            self._master = self._robot.init_effector("agx_gripper")
        try:
            self._servo = ST3215(self._config.port, self._config.servo_id, self._check)
            deadline = time.monotonic() + 0.22
            previous = time.time()
            for _ in range(2):
                while True:
                    self._check()
                    frame = self._master.get_gripper_status()
                    if time.monotonic() >= deadline:
                        raise RuntimeError("主夹爪反馈超时")
                    if frame is not None and frame.timestamp > previous:
                        break
                    time.sleep(0.005)
                self._sample(aligned=True)
                previous = self._snapshot["master_timestamp"]
                time.sleep(0.01)
        except BaseException:
            self.close()
            raise

    def close(self) -> None:
        servo, self._servo = self._servo, None
        self._snapshot = {}
        self._started = self._goal = self._aligned_target = None
        if servo is not None:
            servo.close()

    def step(self) -> dict:
        if self._servo is None:
            raise RuntimeError("夹爪未连接")
        try:
            self._check()
            now = time.monotonic()
            if self._started is None:
                self._started = now
            else:
                if not 0 <= now - self._last <= _STALE:
                    raise RuntimeError("夹爪控制周期超时")
                if now - self._last < _PERIOD:
                    return dict(self._snapshot)
            self._sample(aligned=now - self._started < _SETTLE)
            return dict(self._snapshot)
        except BaseException:
            self.close()
            raise

    def _sample(self, *, aligned: bool):
        start = time.monotonic()
        state = self._servo.read()
        sampled_at = time.time()
        frame = self._master.get_gripper_status()
        if frame is None:
            raise RuntimeError("主夹爪反馈缺失")
        msg = frame.msg
        # SDK 重用反馈对象，解析完成后才更新时间戳。拷贝读数时拒绝跨帧变化。
        stamp = frame.timestamp
        angle, force = float(msg.value), float(msg.force)
        status, mode = msg.status_code, msg.mode
        if (
            stamp != frame.timestamp
            or not 0 <= time.time() - stamp <= _STALE
            or not 0 <= time.monotonic() - start < _PERIOD
            or mode != "angle"
            or not 0 <= angle <= 101
            or not math.isfinite(force)
            or status & 0x3F
        ):
            raise RuntimeError("主夹爪反馈过期、模式不符或状态异常")
        cal = self._config.calibration
        command = None
        if self._config.mode == "follow":
            if status != 0xC0 or abs(force) > 1:
                raise RuntimeError("主夹爪未使能、未归零或受力异常")
            if self._snapshot and (
                (not aligned and stamp <= self._snapshot["master_timestamp"])
                or abs(angle - self._snapshot["master_deg"]) > 10
            ):
                raise RuntimeError("主夹爪反馈停滞或跳变")
            command = self._follow(cal, angle, state, aligned, start, stamp)
        self._last = start
        self._snapshot = {
            "mode": self._config.mode,
            "master_timestamp": stamp,
            "master_deg": angle,
            "master_force_n": force,
            "follower_timestamp": sampled_at,
            "follower_count": state.position,
            "follower_offset_raw": state.offset,
            "follower_mm": (
                cal.width(state.position)
                if cal
                and cal.offset_raw == state.offset
                and cal.closed_count <= state.position <= cal.open_count
                else None
            ),
            "follower_enabled": state.enabled,
            "follower_torque_limit": state.torque,
            "follower_voltage_v": state.voltage,
            "follower_temperature_c": state.temperature,
            "command_count": command,
        }

    def _follow(
        self,
        cal: Calibration,
        angle: float,
        state: ServoState,
        aligned: bool,
        start: float,
        stamp: float,
    ) -> int | None:
        target = cal.target(angle)
        if (
            not state.enabled
            or not 0 < state.torque <= cal.max_torque_pct * 10
            or not cal.min_voltage_v <= state.voltage <= cal.max_voltage_v
            or not 0 < state.temperature < 55
            or state.load >= state.torque
            or state.offset != cal.offset_raw
            or not state.low <= cal.closed_count < cal.open_count <= state.high
            or not 5 <= cal.width(state.position) <= cal.open_mm - 5
            or not 5 <= cal.width(state.goal) <= cal.open_mm - 5
        ):
            raise RuntimeError("从夹爪标定、力矩、供电或反馈异常")
        if self._goal is not None and self._goal != state.goal:
            raise RuntimeError("从夹爪位置指令未生效或被其他程序改写")
        self._goal = state.goal
        if aligned:
            if (
                state.moving
                or abs(state.position - target) > 10
                or abs(state.position - state.goal) > _DELTA
            ):
                raise RuntimeError("主从夹爪未静止对位")
            self._aligned_target = target
            return None
        if abs(state.position - state.goal) > 2 * _DELTA:
            raise RuntimeError("从夹爪跟踪偏差过大")
        if self._aligned_target is not None:
            # 不把初始对位的容差转换成运动，需主端主动越过初始误差区。
            lo, hi = sorted((state.goal, self._aligned_target))
            if lo - _DELTA < target < hi + _DELTA:
                return None
        change = target - state.goal
        if abs(change) < _DELTA:
            return None
        goal = state.goal + max(-_DELTA, min(change, _DELTA))
        if abs(goal - state.position) > 2 * _DELTA:
            raise RuntimeError("从夹爪运动受阻")

        def ready():
            if (
                not 0 <= time.monotonic() - start < _PERIOD
                or not 0 <= time.time() - stamp <= _STALE
            ):
                raise RuntimeError("夹爪读数过期")

        self._servo.move(goal, ready)
        self._aligned_target = None
        self._goal = goal
        return goal
