"""夹爪设备创建、自动标定、配置检查与只读状态。"""

import math
import time
from collections.abc import Callable
from contextlib import AbstractContextManager

from vla_datacenter.configs.gripper import gripper_status
from vla_datacenter.drivers.arm import Arm
from vla_datacenter.runtime.gripper_calibration import GripperCalibration
from vla_datacenter.runtime.grippers import GripperPair, create_gripper_pair
from vla_datacenter.runtime.home_gripper import HomeGripper, open_home_release
from vla_datacenter.runtime.resources import Conflict, ResourceManager

_GRIP_MAX_AGE_S = 0.1


class GripperManager:
    def __init__(self, resources: ResourceManager | None = None) -> None:
        self.calibration = GripperCalibration(resources or ResourceManager())
        self._sample: dict | None = None

    def require_configured(self) -> None:
        if gripper_status()["gripper_mode"] == "invalid":
            raise Conflict("夹爪配置无效，请检查设备标定和文件权限")

    def create_pair(
        self, right_arm: Arm, check: Callable[[], None]
    ) -> GripperPair | None:
        return create_gripper_pair(right_arm, check)

    def open_home_release(
        self, check: Callable[[], None]
    ) -> AbstractContextManager[HomeGripper | None]:
        return open_home_release(check)

    def publish(self, sample: dict | None) -> None:
        # 运动线程只替换快照引用。状态查询不访问设备，不刷新采样时间。
        self._sample = None if sample is None else dict(sample)

    def status(self, *, shadow: str, homing: bool, closed: bool) -> dict:
        return {
            **gripper_status(),
            "follower_grip": self._follower_grip(shadow, homing, closed),
        }

    def _follower_grip(self, shadow: str, homing: bool, closed: bool) -> dict | None:
        sample = self._sample
        if closed or homing or shadow not in ("starting", "on") or not sample:
            return None
        phase = sample.get("follower_phase")
        stamp = sample.get("follower_timestamp")
        width = sample.get("follower_mm")
        load = sample.get("follower_load")
        limit = sample.get("follower_torque_limit")
        if (
            phase not in ("opening", "following", "tightening", "holding")
            or (shadow == "starting" and phase != "opening")
            or not isinstance(stamp, (int, float))
            or not 0 <= time.time() - stamp <= _GRIP_MAX_AGE_S
            or not isinstance(width, (int, float))
            or not math.isfinite(width)
            or not isinstance(load, int)
            or not isinstance(limit, int)
        ):
            return None
        return {"width_mm": width, "load": load, "torque_limit": limit, "phase": phase}
