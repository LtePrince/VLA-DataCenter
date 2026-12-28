"""按右爪手柄角度和单调时间计算左爪意图，不读写设备。"""

from vla_datacenter.configs.gripper import Trigger
from vla_datacenter.drivers.gripper import MasterSample


class GripperSync:
    """接管后的扳机回差和延迟松开。只用新鲜的右爪反馈推进计时。"""

    def __init__(self, trigger: Trigger):
        self._trigger = trigger
        self.reset()

    def reset(self) -> None:
        self.pressed = False
        self._release_at: float | None = None

    @property
    def release_pending(self) -> bool:
        return self._release_at is not None

    def update(self, sample: MasterSample, now: float) -> bool | None:
        """True 夹紧，False 张开，None 取消未执行的夹紧并保持已执行的动作。"""
        if sample.angle_deg <= self._trigger.press_deg:
            self.pressed = True
            self._release_at = None
        elif self.pressed and sample.angle_deg >= self._trigger.release_deg:
            self.pressed = False
            self._release_at = now + self._trigger.release_delay_s

        if self._release_at is not None and now > self._release_at:
            self._release_at = None
        return None if self.release_pending else self.pressed
