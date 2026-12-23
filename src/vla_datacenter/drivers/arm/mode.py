"""单臂人工控制。模式切换和复位各有独立的发送路径。"""

import time
from collections.abc import Callable

from vla_datacenter.configs import ArmConfig

from .base import ArmNotReady
from .codec import create_parser

_SOURCES = {"CAN_CTRL": 0x01, "ETHERNET_CONTROL_MODE": 0x03}
_MODES = {"MOVE_J": (0x01, 0x00), "MOVE_MIT": (0x06, 0xAD)}
_WINDOW = 0.150
_MAX_GAP = 0.050


def _standard(frame, length: int) -> bool:
    return (
        not frame.is_extended_id
        and not frame.is_remote_frame
        and not frame.is_error_frame
        and not frame.is_fd
        and frame.dlc == len(frame.data) == length
    )


def _pack(parser, message, identifier: int, expected: bytes):
    frame = parser.pack(message)
    if (
        frame is None
        or frame.arbitration_id != identifier
        or not _standard(frame, len(expected))
        or frame.data != expected
    ):
        raise ArmNotReady("SDK 控制指令编码异常，已取消发送")
    return frame


def send_reset(config: ArmConfig, *, verify: Callable[[], None]) -> None:
    """使用 NERO reset() 的报文，只发送一次，不发急停、不查询、不等待应答。"""
    try:
        import can
        from pyAgxArm.protocols.can_protocol.msgs.nero.default import ArmMsgMotionCtrl

        # 对照 SDK Driver.reset()。沿用手动控制的编码器，避免启动控制线程。
        request = _pack(
            create_parser(config.sdk_profile),
            ArmMsgMotionCtrl(2),
            0x150,
            b"\x02" + bytes(7),
        )
    except ImportError as exc:
        raise ArmNotReady("请按 requirements-arm.txt 安装 NERO SDK") from exc

    try:
        with can.Bus(
            interface="socketcan", channel=config.channel, ignore_config=True
        ) as bus:
            verify()
            bus.send(request, timeout=0.01)
    except can.CanError as exc:
        raise RuntimeError(f"{config.channel} 复位请求发送结果未知") from exc


def _verify_firmware(bus, request, expected: str):
    # 与 NERO get_firmware 一致，只接受本次查询后的完整 0x4AF 应答。
    deadline = time.monotonic() + 1.0
    queried = time.time()
    bus.send(request, timeout=0.01)
    while (remaining := deadline - time.monotonic()) > 0:
        frame = bus.recv(timeout=remaining)
        if frame is None:
            break
        if frame.arbitration_id != 0x4AF:
            continue
        if (
            not frame.is_rx
            or not _standard(frame, 8)
            or not queried < frame.timestamp <= time.time()
            or time.time() - frame.timestamp > _WINDOW
        ):
            raise ArmNotReady("固件版本应答异常或已过期")
        actual = f"{frame.data[6]}.{frame.data[7]:02d}"
        if actual != expected:
            raise ArmNotReady(f"实测固件 {actual} 与配置 {expected} 不符")
        return
    raise ArmNotReady("未收到固件版本应答")


def _confirm(bus, sent: float, source: int, mode: int):
    # 匹配后继续观察完整窗口，拒绝瞬时切换和回退。0x2A1 不反馈速度百分比。
    deadline = time.monotonic() + _WINDOW
    first = last = None
    count = 0
    arrived = False
    while (remaining := deadline - time.monotonic()) > 0:
        frame = bus.recv(timeout=remaining)
        if frame is None:
            break
        if frame.arbitration_id != 0x2A1 or frame.timestamp <= sent:
            continue
        ts = frame.timestamp
        if (
            not frame.is_rx
            or not _standard(frame, 8)
            or not 0 <= time.time() - ts <= _MAX_GAP
            or (last is not None and not 0 < ts - last <= _MAX_GAP)
        ):
            raise ArmNotReady("模式反馈异常或已过期")
        ctrl, status, move, teach, motion, _, high, low = frame.data
        if (
            status
            or teach
            or high
            or low
            or ctrl not in _SOURCES.values()
            or move not in (1, 6)
            or motion not in (0, 1)
        ):
            raise ArmNotReady("切换期间控制器异常、处于示教或模式未知")
        if (ctrl, move) != (source, mode):
            if first is not None:
                raise ArmNotReady("控制来源或运动模式已回退")
            continue
        if first is None:
            first = ts
        last = ts
        count += 1
        arrived = motion == 0
    if count < 3 or last - first < 0.040 or not 0 <= time.time() - last <= _MAX_GAP:
        raise ArmNotReady("未收到持续匹配的控制来源和运动模式反馈")
    if mode == 1 and not arrived:
        raise ArmNotReady("已反馈 MOVE_J，但上一个目标尚未到位")


def send_mode(
    config: ArmConfig,
    *,
    control_mode: str,
    mode_feedback: str,
    speed_percent: int,
    verify: Callable[[], None],
) -> None:
    """按操作员确认的完整配置单次发送，不下发目标，不使能、失能或回切。"""
    if config.firmware_version not in ("1.11", "1.23"):
        raise ArmNotReady("当前固件尚未验证人工模式切换")
    if (
        not isinstance(control_mode, str)
        or control_mode not in _SOURCES
        or not isinstance(mode_feedback, str)
        or mode_feedback not in _MODES
        or type(speed_percent) is not int
        or not 1 <= speed_percent <= 100
        or not callable(verify)
    ):
        raise ArmNotReady("控制来源、运动模式、速度或检查参数无效")
    source = _SOURCES[control_mode]
    mode, flag = _MODES[mode_feedback]
    try:
        import can
        from pyAgxArm.protocols.can_protocol.msgs.nero.default import ArmMsgReqFirmware
        from pyAgxArm.protocols.can_protocol.msgs.nero.versions import (
            ArmMsgModeCtrlV111,
        )

        # 两档驱动均使用 v111 模式报文。只调用编解码器，无 SDK 控制线程。
        parser = create_parser(config.sdk_profile)
        query = _pack(parser, ArmMsgReqFirmware(), 0x4AF, b"\x01")
        request = _pack(
            parser,
            ArmMsgModeCtrlV111(
                ctrl_mode=source,
                move_mode=mode,
                move_spd_rate_ctrl=speed_percent,
                mit_mode=flag,
            ),
            0x151,
            bytes((source, mode, speed_percent, flag, 0, 0, 0, 0)),
        )
        with can.Bus(
            interface="socketcan",
            channel=config.channel,
            ignore_config=True,
            can_filters=[
                {"can_id": i, "can_mask": 0x7FF, "extended": False}
                for i in (0x4AF, 0x2A1)
            ],
        ) as bus:
            _verify_firmware(bus, query, config.firmware_version)
            verify()
            bus.send(request, timeout=0.01)
            _confirm(bus, time.time(), source, mode)
    except ArmNotReady:
        raise
    except ImportError as exc:
        raise ArmNotReady("请按 requirements-arm.txt 安装 NERO SDK") from exc
    except Exception as exc:
        raise ArmNotReady(f"{config.channel} 模式请求失败，请核对现场反馈") from exc
