"""主从夹爪的同步采样、对位和限速跟随，在双臂运动线程中运行。"""

import time
from collections.abc import Callable
from contextlib import ExitStack

from vla_datacenter.configs.gripper import (
    Calibration,
    GripperConfig,
    load_gripper_config,
)
from vla_datacenter.drivers.arm import Arm
from vla_datacenter.drivers.gripper import (
    FollowerGripper,
    MasterGripper,
    ServoState,
    ST3215Gripper,
)
from vla_datacenter.runtime.devices import open_devices

_PERIOD = 0.035  # 在 50 Hz 运动线程中每两轮采样一次
_STALE = 0.1
_SETTLE = 5.0  # 双臂柔顺过渡期间只观察对位
_DELTA = 3  # 每个目标最多移动三个编码器计数


def create_gripper_pair(
    right_arm: Arm, check: Callable[[], None]
) -> "GripperPair | None":
    config = load_gripper_config()
    if config is None:
        return None
    master = right_arm.create_master_gripper(check)
    follower = ST3215Gripper(
        config.port, config.servo_id, master.check, follow=config.mode == "follow"
    )
    return GripperPair(master, follower, config)


class GripperPair:
    def __init__(
        self, master: MasterGripper, follower: FollowerGripper, config: GripperConfig
    ):
        self.master = master
        self.follower = follower
        self._config = config
        self._devices: ExitStack | None = None
        self._snapshot: dict = {}
        self._started = None
        self._last = 0.0
        self._goal = self._aligned_target = None

    def open(self) -> None:
        if self._devices is not None:
            raise RuntimeError("夹爪已经打开")
        if self._config != load_gripper_config():
            raise RuntimeError("夹爪配置已变更，请重新连接双臂")
        try:
            self._devices = ExitStack()
            self._devices.enter_context(open_devices(self.master, self.follower))
            deadline = time.monotonic() + 0.22
            previous = time.time()
            for _ in range(2):
                self.master.wait_for_update(previous, deadline)
                self._sample(aligned=True)
                previous = self._snapshot["master_timestamp"]
                time.sleep(0.01)
        except BaseException:
            self.close()
            raise

    def close(self) -> None:
        devices, self._devices = self._devices, None
        self._snapshot = {}
        self._started = self._goal = self._aligned_target = None
        if devices is not None:
            devices.close()

    def step(self) -> dict:
        if self._devices is None:
            raise RuntimeError("夹爪未连接")
        try:
            self.master.check()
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
        state = self.follower.read()
        sampled_at = time.time()
        feedback = self.master.read()
        if not 0 <= time.monotonic() - start < _PERIOD:
            raise RuntimeError("主从夹爪采样超时")
        stamp, angle = feedback.timestamp, feedback.angle_deg
        force, status = feedback.force_n, feedback.status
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

        self.follower.move(goal, ready)
        self._aligned_target = None
        self._goal = goal
        return goal
