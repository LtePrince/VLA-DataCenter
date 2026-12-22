from typing import Protocol


class DeviceDriver(Protocol):
    """由持有设备的进程显式管理连接，构造驱动时不访问硬件。"""

    def open(self) -> None:
        """获取设备资源。失败时自行释放已申请的部分资源并抛出异常。"""
        ...

    def close(self) -> None:
        """释放本驱动持有的设备资源。"""
        ...
