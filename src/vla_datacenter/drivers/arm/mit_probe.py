"""单独验证 NERO 的显式 MIT 模式请求，不发送关节目标。"""

import time
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass

from .base import ArmNotReady
from .nero import NeroArm

_MODE = bytes.fromhex("01 06 32 ad 00 00 00 00")
_WINDOW = 0.150


@dataclass(frozen=True)
class ModeReport:
    before: str
    request: bytes
    feedback: tuple[tuple[float, bytes], ...]

    @property
    def result(self) -> str:
        if not self.feedback:
            return "未收到新的状态帧"
        modes = [data[2] for _, data in self.feedback]
        for _, data in self.feedback:
            if data[:2] != b"\x01\x00" or data[3] or any(data[6:]):
                return "控制模式、示教或故障状态异常"
        if all(mode == 1 for mode in modes):
            return "持续反馈 MOVE_J"
        if 6 in modes and any(m != 6 for m in modes[modes.index(6) :]):
            return "曾反馈 MOVE_MIT，随后退出"
        if modes[-1] == 6:
            return "收到 MOVE_MIT"
        return f"最新运动模式为 0x{modes[-1]:02X}"


class _ProbeBus:
    """在本次连接的发送保护内侧检查实际编码，任何额外发送均拒绝。"""

    def __init__(self, bus, verify: Callable[[], None]):
        self._bus = bus
        self._verify = verify
        self.allowed = (0x4AF, b"\x01")
        self.request = None
        self.sent_at = 0.0

    def send(self, msg, timeout=None):
        payload = bytes(msg.data)
        if (
            self.allowed != (msg.arbitration_id, payload)
            or msg.is_extended_id
            or msg.is_remote_frame
            or msg.is_error_frame
            or msg.is_fd
            or msg.dlc != len(payload)
        ):
            raise ArmNotReady("拒绝意外或重复的 CAN 报文")
        self.allowed = None
        self._verify()
        self._bus.send(msg, timeout)
        if msg.arbitration_id == 0x151:
            self.sent_at = time.time()
            self.request = payload

    def shutdown(self):
        self._bus.shutdown()


class NeroMITProbe(NeroArm):
    """仅供独立脚本使用，每次试验新建连接。"""

    def run(self, expected_version: str, verify: Callable[[], None]) -> ModeReport:
        robot = self._connected()
        sender = robot._ctx.get_comm().send_bus
        bus = _ProbeBus(sender._bus, verify)
        sender._bus = bus
        actual = self.verify_firmware()
        if actual != expected_version:
            raise ArmNotReady(f"实测固件 {actual} 与配置 {expected_version} 不符")
        robot.set_auto_set_motion_mode_enabled(False)
        if robot.get_auto_set_motion_mode_enabled() is not False:
            raise ArmNotReady("SDK 自动模式切换未关闭")

        frames = deque(maxlen=128)

        def observe(msg):
            if (
                msg.arbitration_id == 0x2A1
                and msg.is_rx
                and not msg.is_extended_id
                and not msg.is_remote_frame
                and not msg.is_error_frame
                and not msg.is_fd
                and msg.dlc == len(msg.data) == 8
            ):
                frames.append((msg.timestamp, bytes(msg.data)))

        robot._ctx.register_parser_packet_fun(observe)
        before = self._stationary_sample()
        if before.mode_feedback != "MOVE_J":
            raise ArmNotReady(f"当前反馈 {before.mode_feedback}，跳过 J 到 MIT 测试")
        if not frames or frames[-1][1][2] != 1:
            raise ArmNotReady("请求前未观察到有效的 MOVE_J 原始状态帧")
        bus.allowed = (0x151, _MODE)
        robot.set_motion_mode("mit")
        self._connected()
        if bus.request is None:
            raise ArmNotReady("SDK 未发出 0x151")

        # 仅被动观察，不发送目标、不轮询请求、不自动切回。
        time.sleep(_WINDOW)
        self._connected()
        verify()
        feedback = tuple(
            (round((ts - bus.sent_at) * 1000, 3), data)
            for ts, data in tuple(frames)
            if bus.sent_at < ts <= bus.sent_at + _WINDOW
        )
        return ModeReport(before.mode_feedback, bus.request, feedback)
