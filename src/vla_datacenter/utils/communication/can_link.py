"""按事务独立打开 SocketCAN，默认只收帧。"""

from collections.abc import Iterable, Iterator
from contextlib import contextmanager
from typing import TYPE_CHECKING, Self

if TYPE_CHECKING:
    from can import BusABC, Message


def is_standard_frame(frame: "Message", length: int) -> bool:
    """校验经典 CAN 数据帧及长度，收发方向、ID 和时间戳由调用方检查。"""
    return (
        not frame.is_extended_id
        and not frame.is_remote_frame
        and not frame.is_error_frame
        and not frame.is_fd
        and frame.dlc == len(frame.data) == length
    )


class CANLink:
    """只订阅指定的标准帧 ID，不读取 python-can 全局通道配置。"""

    def __init__(self, bus: "BusABC", *, writable: bool = False):
        self._bus = bus
        self._writable = writable

    @classmethod
    @contextmanager
    def open(
        cls, channel: str, identifiers: Iterable[int], *, writable: bool = False
    ) -> Iterator[Self]:
        """进入上下文时才加载 python-can，退出时关闭本次的套接字。"""
        import can

        filters = [
            {"can_id": key, "can_mask": 0x7FF, "extended": False} for key in identifiers
        ]
        try:
            with can.Bus(
                interface="socketcan",
                channel=channel,
                ignore_config=True,
                can_filters=filters,
            ) as bus:
                yield cls(bus, writable=writable)
        except can.CanError as exc:
            raise OSError(str(exc)) from exc

    def recv(self, timeout: float) -> "Message | None":
        """保留原始帧，交给各事务决定异常帧是忽略还是报错。"""
        return self._bus.recv(timeout=timeout)

    def send(self, frame: "Message", timeout: float = 0.010) -> None:
        """仅允许主动事务发送，发送失败不重试。"""
        if not self._writable:
            raise PermissionError("只读 CAN 链路禁止发送")
        self._bus.send(frame, timeout=timeout)
