"""右侧 AGX 主夹爪，借用手臂的 SDK 连接读取角度，可选低力回弹。"""

import math
import time
from collections.abc import Callable

from .base import MasterSample


class AgxGripper:
    def __init__(self, robot, check: Callable[[], None]):
        self._robot = robot
        self._verify = check
        self._effector = None
        self._active = False

    def _check_connection(self) -> None:
        if self._verify() is False:
            raise RuntimeError("双臂控制权丢失")
        if not self._robot.is_connected() or self._robot.has_comm_error():
            raise RuntimeError("主夹爪 CAN 连接异常")

    def open(self) -> None:
        if self._active:
            raise RuntimeError("主夹爪已经打开")
        self._check_connection()
        if self._effector is None:
            # 每条 SDK 连接仅允许注册一次，影子模式中途回 HOME 后复用。
            self._effector = self._robot.init_effector("agx_gripper")
            if self._effector is None:
                raise RuntimeError("主夹爪初始化失败")
        self._active = True

    def close(self) -> None:
        # 连接由手臂持有，关闭夹爪不能断开 CAN。
        self._active = False

    def check(self) -> None:
        if not self._active:
            raise RuntimeError("主夹爪未连接")
        self._check_connection()

    def wait_for_update(self, previous: float, deadline: float) -> None:
        while True:
            self.check()
            frame = self._effector.get_gripper_status()
            if time.monotonic() >= deadline:
                raise RuntimeError("主夹爪反馈超时")
            if frame is not None and frame.timestamp > previous:
                return
            time.sleep(0.005)

    def spring(self, angle: float, force: float, ready: Callable[[], None]) -> None:
        if not 5 <= angle <= 95 or not 0 < force <= 0.3:
            raise RuntimeError("右夹爪回弹指令超出范围")
        self.check()
        ready()
        self._effector.move_gripper_deg(angle, force=force)
        self.check()

    def read(self) -> MasterSample:
        self.check()
        frame = self._effector.get_gripper_status()
        if frame is None:
            raise RuntimeError("主夹爪反馈缺失")
        # SDK 会原地更新同一个对象。复制时拒绝跨帧变化。
        stamp = frame.timestamp
        msg = frame.msg
        angle, force = float(msg.value), float(msg.force)
        status, mode = msg.status_code, msg.mode
        age = time.time() - stamp
        if not 0 <= age <= 0.1:
            raise RuntimeError(f"主夹爪反馈过期或时钟异常（帧龄 {age * 1000:.1f} ms）")
        if (
            stamp != frame.timestamp
            or mode != "angle"
            or not 0 <= angle <= 101
            or not math.isfinite(force)
            or status & 0x3F
        ):
            raise RuntimeError("主夹爪反馈跨帧、模式不符或状态异常")
        return MasterSample(stamp, angle, force, status)
