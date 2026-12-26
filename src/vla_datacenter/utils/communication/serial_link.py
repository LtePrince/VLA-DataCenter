"""通用串口字节流。只在显式打开时加载 pySerial。"""

import math
import time
from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import dataclass
from threading import TIMEOUT_MAX, RLock
from typing import Self


@dataclass(frozen=True)
class SerialConfig:
    """串口配置。通信双方的波特率、数据位、校验位和停止位应一致。"""

    port: str  # 串口设备路径，例如 /dev/ttyUSB0
    baudrate: int = 1_000_000  # 波特率，单位为波特（Bd）
    bytesize: int = 8  # 每个字符的数据位数，不含起始位、校验位和停止位
    parity: str = "N"  # 校验方式，N 为无校验，E 为偶校验，O 为奇校验
    stopbits: int = 1  # 每个字符末尾的停止位数
    timeout: float = 0.010  # 单次读取超时，单位为秒，默认 10 毫秒
    write_timeout: float = 0.010  # 单次写入超时，单位为秒，默认 10 毫秒
    exclusive: bool = True  # 是否请求独占打开串口（仅 POSIX 平台）

    def __post_init__(self) -> None:
        if (
            not isinstance(self.port, str)
            or not self.port.strip()
            or "\x00" in self.port
        ):
            raise ValueError("串口路径无效")
        if type(self.baudrate) is not int or self.baudrate <= 0:
            raise ValueError("波特率必须是正整数")
        if type(self.bytesize) is not int or self.bytesize not in (5, 6, 7, 8):
            raise ValueError("数据位必须是 5、6、7 或 8")
        if self.parity not in ("N", "E", "O", "M", "S"):
            raise ValueError("校验方式必须是 N、E、O、M 或 S")
        if type(self.stopbits) is not int or self.stopbits not in (1, 2):
            raise ValueError("停止位必须是 1 或 2")
        for value in (self.timeout, self.write_timeout):
            if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
                raise ValueError("串口超时时间必须是有限的非负秒数")
        if type(self.exclusive) is not bool:
            raise ValueError("独占选项必须是布尔值")


def _check_size(size: int) -> None:
    if type(size) is not int or size < 0:
        raise ValueError("读取字节数必须是非负整数")


class SerialLink:
    """管理串口连接，按字节收发数据。"""

    def __init__(self, config: SerialConfig):
        """保存 config 指定的串口配置，调用 open() 时才打开设备。"""
        self._config = config
        self._serial = None
        self._lock = RLock()

    def open(self) -> None:
        """打开串口。"""
        with self._lock:
            if self._serial is not None:
                raise RuntimeError("串口已经打开")

            import serial

            config = self._config
            port = serial.Serial(
                port=None,
                baudrate=config.baudrate,
                bytesize=config.bytesize,
                parity=config.parity,
                stopbits=config.stopbits,
                timeout=config.timeout,
                write_timeout=config.write_timeout,
                exclusive=config.exclusive,
            )
            try:
                # 先设置控制线，再打开设备，避免主动拉高 DTR 和 RTS。
                port.dtr = port.rts = False
                port.port = config.port
                port.open()
            except BaseException:
                port.close()
                raise
            self._serial = port

    def close(self) -> None:
        """关闭串口。重复关闭不会再次访问设备。"""
        with self._lock:
            port, self._serial = self._serial, None
            if port is not None:
                port.close()

    def _require_open(self):
        if self._serial is None or not self._serial.is_open:
            raise RuntimeError("串口未打开")
        return self._serial

    @property
    def is_open(self) -> bool:
        """返回本地串口是否已打开。此状态不表示对端设备已响应。"""
        with self._lock:
            return self._serial is not None and self._serial.is_open

    @property
    def in_waiting(self) -> int:
        """返回接收缓冲区中尚未读取的字节数。"""
        with self._lock:
            return self._require_open().in_waiting

    def fileno(self) -> int:
        """返回已打开串口的文件描述符，供设备驱动检查独占与设备身份。"""
        with self._lock:
            return self._require_open().fileno()

    def write(self, data: bytes) -> int:
        """写入 data 并返回字节数。短写时抛出异常，避免重复发送。"""
        if not isinstance(data, (bytes, bytearray)):
            raise TypeError("串口只接受字节数据")
        with self._lock:
            written = self._require_open().write(data)
            if written != len(data):
                raise OSError(f"串口写入不完整，已写入 {written}/{len(data)} 字节")
            return written

    def read(self, size: int) -> bytes:
        """最多读取 size 个字节。超时时返回已收到的数据，可能为空。"""
        _check_size(size)
        with self._lock:
            return self._require_open().read(size)

    def read_exactly(
        self,
        size: int,
        deadline: float,
    ) -> bytes:
        """在截止时间前读满 size 个字节并返回，未读满则抛出超时异常。

        size 是本次需要的总字节数。deadline 是与 time.monotonic() 使用
        同一时钟的绝对截止时间，单位为秒。例如，允许总共等待 10 毫秒时，
        传入 time.monotonic() + 0.010。分次读取时共用同一个截止时间。
        """
        _check_size(size)
        if type(deadline) not in (int, float) or not math.isfinite(deadline):
            raise ValueError("截止时间必须是有限的单调时钟读数")
        # 等待其他事务也计入总时限。
        wait = min(TIMEOUT_MAX, max(0.0, deadline - time.monotonic()))
        if not self._lock.acquire(timeout=wait):
            raise TimeoutError("等待串口事务超时")
        try:
            port = self._require_open()
            original_timeout = port.timeout
            data = bytearray()
            try:
                while len(data) < size:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        break
                    # pySerial 的 timeout 对单次 read 生效，每轮只使用剩余时间。
                    port.timeout = remaining
                    chunk = port.read(size - len(data))
                    if not chunk or time.monotonic() > deadline:
                        break
                    data.extend(chunk)
                if len(data) != size:
                    raise TimeoutError(f"串口读取超时，已收到 {len(data)}/{size} 字节")
                return bytes(data)
            finally:
                if port.timeout != original_timeout:
                    port.timeout = original_timeout
        finally:
            self._lock.release()

    def reset_input_buffer(self) -> None:
        """清空接收缓冲区。"""
        with self._lock:
            self._require_open().reset_input_buffer()

    @contextmanager
    def transaction(self) -> Iterator[None]:
        """用同一把锁保护整个请求和应答过程，避免并发调用交错收发。"""
        with self._lock:
            yield

    def __enter__(self) -> Self:
        """进入 with 代码块时打开串口并返回当前链路对象。"""
        self.open()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        """退出 with 代码块时关闭串口，异常继续向外传播。

        exc_type、exc_val、exc_tb 分别为异常类型、异常实例和回溯对象。
        正常退出时三者均为 None。
        """
        self.close()
