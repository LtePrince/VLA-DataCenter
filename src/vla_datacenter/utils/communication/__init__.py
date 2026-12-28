"""串口与 CAN 链路。导入时不加载硬件依赖。"""

from .can_link import CANLink
from .serial_link import SerialConfig, SerialLink

__all__ = ["CANLink", "SerialConfig", "SerialLink"]
