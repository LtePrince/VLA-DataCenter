from collections.abc import Iterator
from contextlib import ExitStack, contextmanager

from vla_datacenter.drivers.base import DeviceDriver


@contextmanager
def open_devices(*drivers: DeviceDriver) -> Iterator[None]:
    """按顺序连接设备，退出或后续连接失败时逆序释放已连接的设备。"""
    with ExitStack() as stack:
        for driver in drivers:
            driver.open()
            stack.callback(driver.close)
        yield
