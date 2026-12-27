"""程序日志与周期状态输出配置。"""

import math
from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class LogConfig:
    level: str = "INFO"  # 最低输出级别
    state_interval_s: float = 1.0  # 每台设备的周期状态输出间隔，0 表示每次都输出
    queue_size: int = 1024  # 异步输出队列的最大条数

    def __post_init__(self):
        object.__setattr__(self, "level", self.level.upper())
        if self.level not in ("DEBUG", "INFO", "WARNING", "ERROR", "CRITICAL"):
            raise ValueError(f"未知的日志级别 {self.level}")
        if not math.isfinite(self.state_interval_s) or self.state_interval_s < 0:
            raise ValueError("状态输出间隔须为非负有限秒数")
        if type(self.queue_size) is not int or self.queue_size <= 0:
            raise ValueError("日志队列容量须为正整数")
