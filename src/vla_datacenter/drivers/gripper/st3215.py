"""ST3215 独立串口链路。只读寄存器和受限的位置写入，不改变扭矩和校准。"""

import os
import re
import stat
import struct
from collections.abc import Callable
from pathlib import Path

from .base import ServoState


def _unused_device(name: str, proc: Path = Path("/proc")) -> Path:
    device = Path(name).resolve(strict=True)
    if not re.fullmatch(r"/dev/tty(?:ACM|USB)[0-9]+", str(device)):
        raise RuntimeError("从夹爪串口路径异常")
    if not stat.S_ISCHR(device.stat().st_mode):
        raise RuntimeError("从夹爪必须使用串口设备")
    # flock 不覆盖使用其他串口库的旧进程，打开前也检查可见的持有者。
    for pid in proc.iterdir():
        if not pid.name.isdecimal():
            continue
        try:
            for fd in (pid / "fd").iterdir():
                try:
                    if os.readlink(fd) == str(device):
                        raise RuntimeError(f"从夹爪串口已被 PID {pid.name} 占用")
                except FileNotFoundError:
                    continue
        except (ProcessLookupError, FileNotFoundError, PermissionError):
            continue
    return device


def _serial(name: str):
    import fcntl
    import termios

    import serial

    device = _unused_device(name)
    link = serial.Serial(
        port=None,
        baudrate=1_000_000,
        timeout=0.006,
        write_timeout=0.004,
        exclusive=True,
    )
    link.dtr = link.rts = False
    link.port = name
    try:
        link.open()
        fcntl.ioctl(link.fileno(), termios.TIOCEXCL)
        if not os.path.samestat(device.stat(), os.fstat(link.fileno())):
            raise RuntimeError("从夹爪串口发生变化")
        return link
    except BaseException:
        link.close()
        raise


class ST3215Gripper:
    def __init__(
        self, port: str, servo_id: int, check: Callable[[], None], *, follow: bool
    ):
        self._port = port
        self._id = servo_id
        self._check = check
        self._follow = follow
        self._link = None

    def open(self) -> None:
        if self._link is not None:
            raise RuntimeError("从夹爪已经打开")
        self._check()
        self._link = _serial(self._port)

    def close(self) -> None:
        link, self._link = self._link, None
        if link is not None:
            link.close()

    def _request(
        self,
        opcode: int,
        payload: bytes,
        size: int,
        ready: Callable[[], None] | None = None,
    ) -> bytes:
        if self._link is None:
            raise RuntimeError("从夹爪未连接")
        body = bytes((self._id, len(payload) + 2, opcode)) + payload
        packet = b"\xff\xff" + body + bytes((255 - sum(body) % 256,))
        self._check()
        if ready is not None:
            ready()
        if self._link.in_waiting or self._link.write(packet) != len(packet):
            raise RuntimeError("从夹爪串口存在额外数据或发送失败")
        reply = self._link.read(size + 6)
        if reply.startswith(packet[:6]):  # 部分半双工转换器回显请求
            reply += self._link.read(len(packet))
            if not reply.startswith(packet):
                raise RuntimeError("从夹爪回显异常")
            reply = reply[len(packet) :]
        prefix = bytes((255, 255, self._id, size + 2))
        if (
            len(reply) != size + 6
            or not reply.startswith(prefix)
            or sum(reply[2:]) % 256 != 255
            or reply[4] != 0
        ):
            raise RuntimeError("从夹爪响应超时、格式错误或舵机报警")
        return reply[5:-1]

    def read(self) -> ServoState:
        # 一次读取 3..70，减少周期内等待，同时持续核对模式、标定和限矩。
        data = self._request(2, bytes((3, 68)), 68)

        def word(address):
            return struct.unpack_from("<H", data, address - 3)[0]

        if word(3) != 2825 or data[5 - 3] != self._id or data[33 - 3] != 0:
            raise RuntimeError("从夹爪型号、ID 或位置模式不符")
        if (
            not 0 <= word(9) < word(11) <= 4095
            or word(31) > 4095
            or data[40 - 3] not in (0, 1)
            or word(56) > 4095
            or word(60) > 2047
            or data[66 - 3] not in (0, 1)
        ):
            raise RuntimeError("从夹爪寄存器异常")
        return ServoState(
            position=word(56),
            goal=word(42),
            enabled=bool(data[40 - 3]),
            torque=word(48),
            offset=word(31),
            low=word(9),
            high=word(11),
            load=word(60) & 1023,
            voltage=data[62 - 3] / 10,
            temperature=data[63 - 3],
            moving=bool(data[66 - 3]),
        )

    def move(self, position: int, ready: Callable[[], None]):
        # RAM 41..47 为加速度、目标位置、时间和速度。没有通用写寄存器接口。
        if not self._follow:
            raise RuntimeError("观察模式禁止写入从夹爪")
        if not callable(ready):
            raise RuntimeError("缺少从夹爪写入前检查")
        if not 0 < position < 4095:
            raise RuntimeError("从夹爪目标越界")
        self._request(3, struct.pack("<BBHHH", 41, 5, position, 0, 100), 0, ready)
