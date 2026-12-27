"""单臂 SDK 模式诊断，可在模式帧后追加一组实测原位目标。"""

import math
import struct
import time
from collections import deque

from .base import ArmNotReady
from .codec import is_standard_frame
from .mit_probe import _ProbeBus
from .nero import NeroArm, _drift, _State

_WINDOW = 2.0
_STILL_TIME = 0.3
STILL_SPEED_RAD_S = 0.05  # 仅用于模式诊断，容纳静置时的短时速度波动。
_SOURCES = {1: "can", 3: "web"}
_MOVES = {1: "j", 6: "mit"}
MODES = {
    f"{source}-{move}": (ctrl, code)
    for ctrl, source in _SOURCES.items()
    for code, move in _MOVES.items()
}


def _name(source: int, move: int) -> str:
    if source not in _SOURCES or move not in _MOVES:
        raise ArmNotReady(f"不支持的来源或运动模式 {source!r}/{move!r}")
    return f"{_SOURCES[source]}-{_MOVES[move]}"


def validate_hold_case(before: str, target: str) -> None:
    if MODES[target][0] != 1 or MODES[before][1] == MODES[target][1]:
        raise ValueError("原位对照只允许切换 J ↔ MIT，且目标来源必须是 CAN")


def _hold_frames(target: str, angles: tuple[float, ...]) -> list[tuple[int, bytes]]:
    """独立算出允许 SDK 发出的原位载荷，避免零目标或单位错误。"""
    if target == "can-j":
        mdeg = [round(math.degrees(a) * 1000) for a in angles] + [0]
        return [
            (cid, struct.pack(">ii", mdeg[2 * i], mdeg[2 * i + 1]))
            for i, cid in enumerate((0x155, 0x156, 0x157, 0x170))
        ]
    # v111 起 MIT 为 16 位位置 + 4 个 12 位字段，依次为 0、10、0.8、0。
    tail = bytes.fromhex("7f f0 51 94 77 ff")
    return [
        (0x15A + i, struct.pack(">H", int((a + 12.5) * 65535 / 25)) + tail)
        for i, a in enumerate(angles)
    ]


class _ModeProbeBus(_ProbeBus):
    """沿用单帧校验，按顺序逐一放行预期目标。"""

    def __init__(self, bus, verify):
        super().__init__(bus, verify)
        self.pending = deque()
        self.hold_tx = []
        self.sample_time = 0.0

    def send(self, msg, timeout=None):
        if not self.pending:
            return super().send(msg, timeout)
        if not 0 <= time.time() - self.sample_time <= 0.15:
            raise ArmNotReady("原位反馈已过期，停止发送目标")
        if self.allowed is not None:
            # auto 在 move_mit 内先发模式帧，匹配通过后才允许取出 J1 目标。
            return super().send(msg, timeout)
        self.allowed = self.pending.popleft()
        super().send(msg, timeout)
        now = time.time()
        # 直发 J1 没有模式帧，以唯一一帧目标成功提交的时刻为起点。
        if self.request is None:
            self.sent_at = now
        self.hold_tx.append(
            {
                "ms": round((now - self.sent_at) * 1000, 3),
                "id": hex(msg.arbitration_id),
                "data": bytes(msg.data).hex(),
            }
        )


def _summarize(before: str, target: str, frames: list[tuple[float, str]]) -> dict:
    """分别报告 150 ms 内的末帧、最终稳定模式及到位位。"""
    states = []
    for delay, payload in frames:
        data = bytes.fromhex(payload)
        if data[1] or data[3] or data[6:] != bytes(2) or data[4] not in (0, 1):
            raise ArmNotReady(f"控制器异常、示教或执行状态未知，0x2A1={payload}")
        states.append((delay, _name(data[0], data[2]), data[4] == 0))
    if not states:
        raise ArmNotReady("请求后未收到新的 0x2A1")
    last, actual, arrived = states[-1]
    first_match = next((ms for ms, name, _ in states if name == target), None)
    at_150 = next((name for ms, name, _ in reversed(states) if ms <= 150), None)
    # 用末段连续一致的状态判断，短暂出现目标模式后退回要单独报告。
    start = len(states) - 1
    while start and states[start - 1][1] == actual:
        start -= 1
    gaps = [b[0] - a[0] for a, b in zip(states, states[1:])]
    if (
        len(states) - start < 3
        or last - states[start][0] < 40
        or _WINDOW * 1000 - last > 50
        or states[0][0] > 50
        or any(gap < 0 or gap > 50 for gap in gaps)
    ):
        result = "unstable"
    elif actual == target:
        result = "matched"
    elif first_match is not None:
        result = "rollback"
    elif actual == before:
        result = "unchanged"
    else:
        result = "partial"
    return {
        "result": result,
        "actual": actual,
        "arrived": arrived,
        "first_match_ms": first_match,
        "at_150ms": at_150,
    }


class NeroModeProbe(NeroArm):
    """一次连接只服务于一场人工诊断，复用现有独占锁与 SDK 发送白名单。"""

    def prepare(self, expected_version: str) -> None:
        robot = self._connected()
        sender = robot._ctx.get_comm().send_bus
        if self._lease is None or sender._manual_mode:
            raise ArmNotReady("模式测试需要独立持锁的显式切换会话")
        self._bus = _ModeProbeBus(sender._bus, self._lease.verify)
        sender._bus = self._bus
        version = self.verify_firmware()
        if version != expected_version:
            raise ArmNotReady(f"实测固件 {version} 与配置 {expected_version} 不符")
        robot.set_auto_set_motion_mode_enabled(False)
        if robot.get_auto_set_motion_mode_enabled() is not False:
            raise ArmNotReady("SDK 自动模式切换未关闭")
        self._frames = deque(maxlen=4096)
        self.partial_report = None

        def capture(frame):
            if (
                frame.arbitration_id == 0x2A1
                and frame.is_rx
                and is_standard_frame(frame, 8)
            ):
                self._frames.append((frame.timestamp, bytes(frame.data)))

        robot._ctx.register_parser_packet_fun(capture)

    def _sample(
        self, origin: _State | None, report: dict | None = None
    ) -> _State | None:
        self._lease.verify()
        state = self._read_state()
        if state is None:
            if origin is not None:
                raise ArmNotReady("七轴反馈中断")
            return None
        if not all(state.enabled):
            raise ArmNotReady("七轴未全部使能，测试不会改变使能状态")
        if origin:
            drift = _drift(state.sample, origin.sample)
            if report is not None:
                report["max_drift_deg"] = max(
                    report["max_drift_deg"], math.degrees(drift)
                )
            if drift > math.radians(0.2):
                raise ArmNotReady("关节偏移超过 0.2°，停止后续切换")
        for index in range(1, 8):
            motor = getattr(self._robot._parser, f"motor_state_{index}", None)
            if motor is None and origin is None:
                return None
            if motor is None or not 0 <= time.time() - motor.timestamp <= 0.15:
                raise ArmNotReady(f"J{index} 速度反馈缺失或过期")
            velocity = motor.msg.velocity
            if not abs(velocity) <= STILL_SPEED_RAD_S:
                raise ArmNotReady(
                    f"J{index} 未静止，速度 {velocity:.3f} rad/s，"
                    f"阈值 ±{STILL_SPEED_RAD_S} rad/s，停止后续切换"
                )
        return state

    def _stationary(self) -> tuple[str, _State]:
        # 通用 NeroArm.poll() 只接受 CAN 来源，这里也要接受 WEB。
        deadline = time.monotonic() + 2
        origin = None
        while time.monotonic() < deadline:
            state = self._sample(origin)
            if state is not None:
                if state.sample.mode_feedback not in ("MOVE_J", "MOVE_MIT"):
                    raise ArmNotReady("当前运动模式不是 J 或 MIT")
                name = _name(state.source, 6 if state.sample.mit else 1)
                if name.endswith("-j") and state.motion != 0:
                    raise ArmNotReady("MOVE_J 未到位，停止后续切换")
                if origin is None:
                    origin, initial = state, name
                    start = time.monotonic()
                elif name != initial:
                    raise ArmNotReady("静止检查期间模式已变化")
                elif (
                    time.monotonic() - start >= _STILL_TIME
                    and state.sample.oldest_time > origin.sample.status_time
                ):
                    return name, state
            time.sleep(0.01)
        raise ArmNotReady("等待完整且持续更新的七轴静止反馈超时")

    def stationary(self) -> str:
        return self._stationary()[0]

    def transition(
        self,
        before: str,
        target: str,
        speed: int,
        *,
        hold_once: bool = False,
        j1_mit: str | None = None,
    ) -> dict:
        """模式请求、七轴原位对照或 J1 单帧对照。失败不补发、不回切。"""
        self.partial_report = None
        if before not in MODES or target not in MODES or before == target:
            raise ValueError("请指定不同的有效起点和目标")
        if type(speed) is not int or not 1 <= speed <= 100:
            raise ValueError("速度百分比应为 1 到 100")
        if hold_once:
            validate_hold_case(before, target)
        if j1_mit is not None:
            if hold_once or (before, target, j1_mit) not in {
                ("can-j", "can-mit", "direct"),
                ("can-j", "can-mit", "explicit"),
                ("can-j", "can-mit", "auto"),
                ("web-j", "web-mit", "direct"),
            }:
                raise ValueError("J1 对照须保持来源且仅发单轴目标，WEB 只允许直发")
        send_mode = j1_mit != "direct"
        auto = j1_mit == "auto"
        actual, origin = self._stationary()
        if actual != before:
            raise ArmNotReady(f"起点已变为 {actual}，本次未发送")
        robot = self._connected()
        source, move = MODES[target]
        angles = origin.sample.angles
        holds = []
        if hold_once or j1_mit:
            self.validate_target(angles)
            if robot.get_auto_set_motion_mode_enabled() is not False:
                raise ArmNotReady("SDK 自动模式切换未关闭")
            holds = _hold_frames(target, angles[:1] if j1_mit else angles)
        if not self._frames:
            raise ArmNotReady("未观察到原始 0x2A1 帧")
        timestamp, raw = self._frames[-1]
        if not 0 <= time.time() - timestamp <= 0.05 or _name(raw[0], raw[2]) != before:
            raise ArmNotReady("发送前 0x2A1 过期或起点已变化")
        if j1_mit and raw[4] != 0:
            raise ArmNotReady("发送前 MOVE_J 未到位，未发送 J1 目标")
        report = self.partial_report = {
            "before": before,
            "target": target,
            "speed_percent": speed if send_mode else None,
            "before_rx": raw.hex(),
        }
        if j1_mit:
            report.update(j1_mit=j1_mit, before_angles_rad=angles)
        if holds:
            self._bus.hold_tx = []
            self._bus.sample_time = origin.sample.oldest_time
            report.update(
                hold_angles_rad=angles[:1] if j1_mit else angles,
                hold_tx=self._bus.hold_tx,
                max_drift_deg=0.0,
            )
        self._bus.request = None
        self._bus.sent_at = 0.0
        self._bus.allowed = None
        try:
            if auto:
                robot.set_auto_set_motion_mode_enabled(True)
            if j1_mit:
                enabled = robot.get_auto_set_motion_mode_enabled()
                report["auto_set_motion_mode_enabled"] = enabled
                if enabled is not auto:
                    raise ArmNotReady("SDK 自动模式切换开关与测试组不符")
            if send_mode:
                # 只改 SDK 缓存，避免 set_speed_percent 额外发送模式帧。
                robot._msg_mode.ctrl_mode = source
                robot._msg_mode.move_spd_rate_ctrl = speed
                expected = bytes(
                    (source, move, speed, 0xAD if move == 6 else 0, 0, 0, 0, 0)
                )
                self._bus.allowed = (0x151, expected)
                if not auto:
                    robot.set_motion_mode(target.split("-")[1])
                    self._connected()
                    if self._bus.request is None:
                        raise ArmNotReady("SDK 未发出 0x151")
            deadline = time.monotonic() + _WINDOW
            if holds:
                self._bus.pending.extend(holds)
                if j1_mit:
                    robot.move_mit(
                        joint_index=1,
                        p_des=angles[0],
                        v_des=0.0,
                        kp=10.0,
                        kd=0.8,
                        t_ff=0.0,
                    )
                elif target == "can-j":
                    robot.move_j(list(angles))
                else:
                    self.command(angles, check=self._lease.verify)
                self._connected()
                if auto and self._bus.request is None:
                    raise ArmNotReady("SDK 未自动发出 0x151")
                if self._bus.pending:
                    raise ArmNotReady("SDK 未完整发送原位目标")
            while time.monotonic() < deadline:
                time.sleep(0.01)
                self._sample(origin, report if holds else None)
        finally:
            self._bus.pending.clear()
            self._bus.allowed = None
            if self._bus.sent_at:
                sent = self._bus.sent_at
                mode_frame = self._bus.request
                report.update(
                    tx=mode_frame.hex() if mode_frame is not None else None,
                    sent_at=sent,
                    frames=[
                        (round((ts - sent) * 1000, 3), raw.hex())
                        for ts, raw in self._frames.copy()
                        if 0 < ts - sent <= _WINDOW
                    ],
                )
            if auto:
                robot.set_auto_set_motion_mode_enabled(False)
        report.update(_summarize(before, target, report["frames"]))
        return report
