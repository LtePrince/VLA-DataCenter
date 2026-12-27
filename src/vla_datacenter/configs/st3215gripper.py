"""单个 ST3215 夹爪的机械标定和运动参数。"""

from dataclasses import dataclass


@dataclass(slots=True)
class ST3215GripperConfig:
    """ST3215 夹爪配置，支持在运行时更新。"""

    # 机械标定
    closed_count: int  # 完全闭合时的编码器位置，单位为格
    open_count: int  # 完全张开时的编码器位置，单位为格

    # 运动参数
    speed: int  # 位置模式下的速度上限原值，单位由 PHASE 决定
    acceleration: int  # 加减速度原值，范围 0～254
    torque_limit: int  # 运行限矩原值，范围 0～1000，每格 0.1%

    @property
    def grip_count(self) -> int:
        """夹持目标随标定更新，比全闭位置少 100 格。"""
        return self.closed_count - 100
