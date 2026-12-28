"""双臂运动任务和单次连接的控制入口。"""

from .manager import MotionManager
from .pair import MotionPair

__all__ = ["MotionManager", "MotionPair"]
