"""ST3215 总线舵机通信协议。"""

import time
from collections.abc import Callable
from enum import IntEnum

from vla_datacenter.utils.communication import SerialLink


class Instruction(IntEnum):
    """舵机指令类型。"""

    PING = 0x01  # 检查设备响应
    READ = 0x02  # 读取寄存器
    WRITE = 0x03  # 写入寄存器


HEADER = b"\xff\xff"  # 数据帧帧头
FRAME_OVERHEAD = 6  # 固定帧开销，单位为字节
BROADCAST_ID = 0xFE  # 广播地址


class ST3215Protocol:
    """ST3215 舵机通信协议，负责数据帧编解码及请求应答。"""

    def __init__(
        self,
        link: SerialLink,
        timeout: float = 0.010,
    ):
        """
        初始化协议对象。

        link: 串口通信链路对象。
        timeout: 请求写完后接收回显和应答的总时限，单位为秒，默认 10 毫秒。
        """
        self._link = link
        self._timeout = timeout

    # ==================== 数据帧编解码 ====================

    @staticmethod
    def _checksum(data: bytes) -> int:
        """
        计算协议校验和。

        data: 从设备 ID 到最后一个参数的字节数据。
        返回值: 8 位校验和。
        """
        return (~sum(data)) & 0xFF

    @classmethod
    def _encode(
        cls,
        servo_id: int,
        instruction: Instruction,
        parameters: bytes,
    ) -> bytes:
        """
        编码请求帧。

        servo_id: 目标舵机 ID。
        instruction: 指令类型。
        parameters: 指令参数字节。
        返回值: 完整请求帧。
        """
        length = len(parameters) + 2
        body = bytes((servo_id, length, instruction)) + parameters
        checksum = cls._checksum(body)
        return HEADER + body + bytes((checksum,))

    @classmethod
    def _decode(
        cls,
        packet: bytes,
        servo_id: int,
        expected_size: int,
    ) -> bytes:
        """
        校验并解析应答帧。

        packet: 完整应答帧。
        servo_id: 预期应答设备 ID。
        expected_size: 预期数据区长度，单位为字节。
        返回值: 校验通过的有效数据。
        """
        if len(packet) != expected_size + FRAME_OVERHEAD:
            raise RuntimeError("应答帧长度错误")

        prefix = HEADER + bytes((servo_id, expected_size + 2))

        if not packet.startswith(prefix):
            raise RuntimeError("应答帧头、ID 或长度字段错误")

        if cls._checksum(packet[2:-1]) != packet[-1]:
            raise RuntimeError("应答帧校验和错误")

        if packet[4] != 0:
            raise RuntimeError(f"舵机返回错误码 0x{packet[4]:02X}")

        return packet[5:-1]

    # ==================== 通信事务 ====================

    def _handle_echo(
        self,
        request: bytes,
        received: bytes,
        deadline: float,
    ) -> bytes:
        """
        识别并处理串口回显。

        request: 已发送的完整请求帧。
        received: 当前已经接收到的字节。
        deadline: 基于单调时钟的绝对截止时间。
        返回值: 去除已确认回显后的应答数据。
        """
        if not received.startswith(request[:FRAME_OVERHEAD]):
            return received

        received += self._link.read_exactly(len(request), deadline)

        if not received.startswith(request):
            raise RuntimeError("串口回显与请求不一致")

        return received[len(request) :]

    def _read_response(
        self,
        request: bytes,
        expected_size: int,
        deadline: float,
    ) -> bytes:
        """
        接收完整应答帧。

        request: 已发送的请求帧。
        expected_size: 预期应答数据区长度。
        deadline: 基于单调时钟的绝对截止时间。
        返回值: 完整应答帧。
        """
        size = FRAME_OVERHEAD + expected_size

        received = self._link.read_exactly(size, deadline)

        return self._handle_echo(request, received, deadline)

    def _exchange(
        self,
        servo_id: int,
        instruction: Instruction,
        parameters: bytes,
        response_size: int,
        *,
        before_write: Callable[[], None] | None = None,
    ) -> bytes:
        """
        执行一次完整的请求应答事务。

        servo_id: 目标舵机 ID。
        instruction: 指令类型。
        parameters: 指令参数。
        response_size: 预期返回的数据字节数。
        before_write: 实际写入串口前执行的可选回调。
        返回值: 校验通过的应答数据。
        """
        # 一次事务必须能匹配唯一的应答设备，广播写入没有应答。
        if type(servo_id) is not int or not 0 <= servo_id < BROADCAST_ID:
            raise ValueError("单播舵机 ID 须在 0～253 之间")
        request = self._encode(servo_id, instruction, parameters)

        with self._link.transaction():
            if self._link.in_waiting:
                raise RuntimeError("串口存在未读数据")

            if before_write is not None:
                before_write()

            self._link.write(request)

            deadline = time.monotonic() + self._timeout

            packet = self._read_response(request, response_size, deadline)

            return self._decode(packet, servo_id, response_size)

    # ==================== 公开接口 ====================

    def ping(self, servo_id: int) -> None:
        """
        检查舵机是否正常响应。

        servo_id: 目标舵机 ID。
        通信失败或设备报警时抛出异常。
        """
        self._exchange(
            servo_id=servo_id,
            instruction=Instruction.PING,
            parameters=b"",
            response_size=0,
        )

    def read_registers(
        self,
        servo_id: int,
        address: int,
        size: int,
    ) -> bytes:
        """
        读取连续寄存器。

        servo_id: 目标舵机 ID。
        address: 起始寄存器地址。
        size: 读取字节数。
        返回值: 寄存器原始字节数据。
        """
        # 应答的单字节长度字段还包含状态码和校验和。
        if not 1 <= size <= 253 or not 0 <= address <= 256 - size:
            raise ValueError("读取长度或寄存器地址范围无效")
        parameters = bytes((address, size))

        return self._exchange(
            servo_id=servo_id,
            instruction=Instruction.READ,
            parameters=parameters,
            response_size=size,
        )

    def write_registers(
        self,
        servo_id: int,
        address: int,
        data: bytes,
        *,
        before_write: Callable[[], None] | None = None,
    ) -> None:
        """
        写入连续寄存器。

        servo_id: 目标舵机 ID。
        address: 起始寄存器地址。
        data: 待写入的原始字节数据。
        before_write: 实际写入串口前执行的可选回调。
        """
        # 写请求还需要一个字节存放起始地址。
        if not 1 <= len(data) <= 252 or not 0 <= address <= 256 - len(data):
            raise ValueError("写入长度或寄存器地址范围无效")
        parameters = bytes((address,)) + data

        self._exchange(
            servo_id=servo_id,
            instruction=Instruction.WRITE,
            parameters=parameters,
            response_size=0,
            before_write=before_write,
        )
