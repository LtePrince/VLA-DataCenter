"""单个 ST3215 夹爪的机械标定和运动参数。"""

from dataclasses import dataclass

# 标定校验针对两个机械止挡之间的总行程，单位为编码器格。
CALIBRATION_SPAN = (700, 1400)


@dataclass(slots=True)
class ST3215GripperConfig:
    """ST3215 夹爪配置，支持在运行时更新。"""

    # 机械标定
    closed_count: int  # 完全闭合时的编码器位置，单位为格
    open_count: int  # 实测张开止挡的编码器位置，单位为格

    # 运动参数
    speed: int  # 位置模式下的速度上限原值，单位由 PHASE 决定
    acceleration: int  # 加减速度原值，范围 0～254
    torque_limit: int  # 运行限矩原值，范围 0～1000，每格 0.1%
    target_opening: float = 1.0  # 工作张开距离占完整机械行程的比例

    @property
    def target_open_count(self) -> int:
        """使用当前标定端点换算工作张开目标。"""
        span = self.open_count - self.closed_count
        return round(self.closed_count + span * self.target_opening)

    @property
    def grip_count(self) -> int:
        """夹持目标随标定更新，比全闭位置少 100 格。"""
        return self.closed_count - 100
