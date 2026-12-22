"""ST3215 独立串口链路。只写 RAM 中的位置、使能和托管运行限矩。"""

import os
import re
import stat
import struct
import time
from collections.abc import Callable
from pathlib import Path

from .base import ServoState

# ST3215 RAM 41、44、46 的原始值，依次为加速度、时间、速度。
_HOLD_PROFILE = (5, 0, 100)
_TRACKING_PROFILE = (100, 0, 3000)
_BASE_LIMIT = 200
_RESTORE_LIMIT = struct.pack("<BH", 48, _BASE_LIMIT)
_READ_LIMIT = bytes((48, 2))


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
        self,
        port: str,
        servo_id: int,
        check: Callable[[], None],
        *,
        follow: bool,
        managed: bool = False,
        position_enables_torque: bool = False,
        boost_limit: int | None = None,
    ):
        self._port = port
        self._id = servo_id
        self._check = check
        self._follow = follow
        self._managed = managed
        self._position_enables_torque = position_enables_torque
        self._boost_limit = boost_limit
        self._restore_limit = False
        self._must_release = False
        self._motion_profile: tuple[int, int, int] | None = None
        self._link = None

    def open(self) -> None:
        if self._link is not None:
            raise RuntimeError("从夹爪已经打开")
        self._check()
        self._link = _serial(self._port)

    def close(self) -> None:
        if self._link is None:
            return
        try:
            if self._must_release:
                self.release()
        finally:
            link, self._link = self._link, None
            self._must_release = False
            self._restore_limit = False
            self._motion_profile = None
            link.close()

    def release(self) -> None:
        if self._link is None or not self._must_release:
            raise RuntimeError("未接管左夹爪，不能卸力")
        self._motion_profile = None
        try:
            self._disable()
            if self._restore_limit:
                self._restore_after_disable()
        finally:
            self._must_release = False

    def release_for_home(self) -> None:
        """独立回位只关闭扭矩，无须先写位置或使能。"""
        if (
            self._link is None
            or not (self._managed and self._follow)
            or self._must_release
        ):
            raise RuntimeError("回 HOME 卸力需要独立的托管左爪连接")
        self._check()
        # 开始卸力后即使收到取消也要读回确认，再由双臂线程中止轨迹。
        self._must_release = True
        self.release()

    def _disable(self) -> None:
        # CAN 故障时仍持有排他串口，先卸力，禁止重发任何位置或加力指令。
        for _ in range(3):
            try:
                if self._link.in_waiting:
                    self._link.reset_input_buffer()
                self._request(3, bytes((40, 0)), 0)
                time.sleep(0.003)
                if all(
                    self._request(2, bytes((40, 1)), 1) == bytes((0,)) for _ in range(2)
                ):
                    return
            except (RuntimeError, OSError):
                continue
        raise RuntimeError("无法确认左夹爪已卸力，请立即核对现场")

    def _restore_after_disable(self) -> None:
        # 加力写入丢应答时也要检查实值。卸力后只允许降到 200，绝不抬高限矩。
        try:
            current = self._read_limit(cleanup=True)
            if current > _BASE_LIMIT:
                self._request(3, _RESTORE_LIMIT, 0, cleanup=True)
                current = self._read_limit(cleanup=True)
            if current != _BASE_LIMIT:
                raise RuntimeError(f"限矩回读 {current}")
            self._restore_limit = False
        except (RuntimeError, OSError) as exc:
            raise RuntimeError("左夹爪已卸力，未确认限矩恢复至 20%，请检查") from exc
        finally:
            try:
                if self._request(2, bytes((40, 1)), 1) != b"\x00":
                    raise RuntimeError("恢复限矩后使能位异常")
            except (RuntimeError, OSError):
                self._disable()

    def _read_limit(self, *, cleanup: bool = False) -> int:
        data = self._request(2, _READ_LIMIT, 2, cleanup=cleanup)
        return int.from_bytes(data, "little")

    def set_torque_limit(
        self, state: ServoState, limit: int, ready: Callable[[], None]
    ) -> None:
        if not (
            self._managed
            and self._follow
            and self._must_release
            and state.enabled
            and self._boost_limit is not None
            and callable(ready)
        ):
            raise RuntimeError("左夹爪未接管或未配置加力，禁止写限矩")
        if not (
            type(limit) is int
            and _BASE_LIMIT <= limit <= self._boost_limit <= min(400, state.max_torque)
            and _BASE_LIMIT <= state.torque <= self._boost_limit
            and (limit == _BASE_LIMIT or 0 < limit - state.torque <= 50)
        ):
            raise RuntimeError("左夹爪运行限矩或加力步长异常")
        # 2080 左爪闭合时位置减小。运动位不区分方向，正速度表示正在张开。
        if limit > _BASE_LIMIT and (
            not 0 < state.load <= state.torque
            or state.load_reverse
            or state.speed > 0
            or state.goal >= state.position
        ):
            raise RuntimeError("左夹爪未确认闭合受力，禁止加力")
        # 发包前标记，丢应答也必须走卸力及恢复路径。加力写入不重试。
        self._restore_limit = True
        self._request(3, struct.pack("<BH", 48, limit), 0, ready)
        actual = self._read_limit()
        if actual != limit:
            raise RuntimeError(f"左夹爪限矩写入未确认（应为 {limit}，回读 {actual}）")
        self._restore_limit = limit != _BASE_LIMIT
        ready()

    def _request(
        self,
        opcode: int,
        payload: bytes,
        size: int,
        ready: Callable[[], None] | None = None,
        *,
        cleanup: bool = False,
    ) -> bytes:
        if self._link is None:
            raise RuntimeError("从夹爪未连接")
        body = bytes((self._id, len(payload) + 2, opcode)) + payload
        packet = b"\xff\xff" + body + bytes((255 - sum(body) % 256,))
        releasing = self._must_release and (
            (opcode == 3 and payload == bytes((40, 0)))
            or (opcode == 2 and payload == bytes((40, 1)))
            or (
                cleanup
                and self._restore_limit
                and (
                    (opcode == 3 and payload == _RESTORE_LIMIT)
                    or (opcode == 2 and payload == _READ_LIMIT)
                )
            )
        )
        if not releasing:
            self._check()
        if ready is not None:
            ready()
        if self._link.in_waiting:
            raise RuntimeError("从夹爪串口存在额外数据")
        if self._managed and opcode == 3 and not releasing:
            # ST3215 写目标也可能打开力矩。即使写入超时或应答丢失，退出时仍需卸力。
            self._must_release = True
        if self._link.write(packet) != len(packet):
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

        def signed_word(address):
            # ST3215 用最高位表示方向，低 15 位为幅值。
            raw = word(address)
            return -(raw & 0x7FFF) if raw & 0x8000 else raw

        if word(3) != 2825 or data[5 - 3] != self._id or data[33 - 3] != 0:
            raise RuntimeError("从夹爪型号、ID 或位置模式不符")
        if data[64 - 3]:
            raise RuntimeError("从夹爪存在待执行指令")
        if data[65 - 3]:
            raise RuntimeError(f"从夹爪舵机故障 0x{data[65 - 3]:02X}")
        # 自动张开和跟随阶段复用周期反馈核对参数，原位使能阶段不作此要求。
        if (
            self._motion_profile
            and (data[41 - 3], word(44), word(46)) != self._motion_profile
        ):
            raise RuntimeError("左夹爪跟随运动参数回读异常")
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
            max_torque=word(16),
            offset=word(31),
            low=word(9),
            high=word(11),
            load=word(60) & 1023,
            load_reverse=bool(word(60) & 1024),
            voltage=data[62 - 3] / 10,
            temperature=data[63 - 3],
            moving=bool(data[66 - 3]),
            speed=signed_word(58),
            current=signed_word(69),
            feedback_goal=word(67),
        )

    def engage(self, state: ServoState, ready: Callable[[], None]) -> None:
        if not self._managed or not self._follow or self._must_release:
            raise RuntimeError("不允许接管左夹爪")
        if state.enabled or state.feedback_goal != state.position:
            raise RuntimeError("左夹爪已使能或反馈目标与位置不符")

        def read_hold() -> ServoState:
            ready()
            sample = self.read()
            sample.check_hold(state, require_enabled=False)
            return sample

        if self._position_enables_torque or state.goal != state.position:
            # 2080 只用一次原位写入接管。其他设备有旧目标时也先同步。
            self.move(state.position, ready)
            # 2080 实测首帧仍卸力，次帧才使能。该型号写过位置后只读确认。
            for _ in range(2):
                if read_hold().enabled:
                    return
            if self._position_enables_torque:
                # 即使反馈滞后也不补发使能，运行层最后一帧必须确认使能。
                return

        self._request(3, bytes((40, 1)), 0, ready)
        # 使能位也可能滞后一帧。运行层随后独立回读，必须已使能才允许回弹。
        read_hold()

    def move(
        self, position: int, ready: Callable[[], None], *, tracking: bool = False
    ) -> None:
        # RAM 41..47 为加速度、目标位置、时间和速度。没有通用写寄存器接口。
        if not self._follow:
            raise RuntimeError("观察模式禁止写入从夹爪")
        if tracking and not (self._managed and self._must_release):
            raise RuntimeError("左夹爪未接管，禁止使用跟随速度")
        if not callable(ready):
            raise RuntimeError("缺少从夹爪写入前检查")
        if not 0 < position < 4095:
            raise RuntimeError("从夹爪目标越界")
        acc, period, speed = _TRACKING_PROFILE if tracking else _HOLD_PROFILE
        managed_motion = self._managed and self._must_release
        payload = struct.pack("<BBHHH", 41, acc, position, period, speed)
        self._request(3, payload, 0, ready)
        if managed_motion:
            self._motion_profile = (acc, period, speed)
