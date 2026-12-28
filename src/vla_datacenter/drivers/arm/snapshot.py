"""仅在拍摄快照期间被动接收双臂角度，按图像的主机接收时间逐组匹配。"""

import math
from collections.abc import Iterator, Mapping
from concurrent.futures import FIRST_EXCEPTION, ThreadPoolExecutor, wait
from contextlib import ExitStack, contextmanager
from dataclasses import dataclass
from threading import Event

from vla_datacenter.configs import ArmConfig, Side

from .codec import create_parser, is_standard_frame
from .feedback import _ANGLES, _MAX_AGE, FeedbackUnavailable


@dataclass(frozen=True)
class AngleGroup:
    can_id: int
    group: str
    timestamp_s: float
    payload: bytes
    angles: tuple[float, ...]


def _decode(parser, frames, target: float) -> tuple[AngleGroup, ...]:
    groups = []
    for index, (can_id, name) in enumerate(_ANGLES.items()):
        frame = min(
            frames[can_id], key=lambda f: abs(f.timestamp - target), default=None
        )
        if (
            frame is None
            or not target - _MAX_AGE <= frame.timestamp <= target + _MAX_AGE
        ):
            raise FeedbackUnavailable(f"图像前后 150 ms 内缺少 {name} 角度反馈")
        parser.parse_packet(frame)
        msg = getattr(parser, name).msg
        start = index * 2 + 1
        angles = tuple(
            getattr(msg, f"joint_{i}") for i in range(start, min(start + 2, 8))
        )
        groups.append(
            AngleGroup(can_id, name, frame.timestamp, bytes(frame.data), angles)
        )
    return tuple(groups)


class _AngleCapture:
    def __init__(self, stack: ExitStack, parsers, buses):
        self._parsers = parsers
        self._stop = Event()
        self._target: float | None = None
        pool = stack.enter_context(ThreadPoolExecutor(max_workers=2))
        stack.callback(self._stop.set)
        self._readers = {
            side: pool.submit(self._read, bus) for side, bus in buses.items()
        }

    def _read(self, bus):
        # 等待相机期间持续排空 SocketCAN 队列，以免相机慢帧时丢失后续反馈。
        frames = {key: [] for key in _ANGLES}
        while not self._stop.is_set():
            target = self._target
            if target is not None and all(
                group and group[-1].timestamp >= target for group in frames.values()
            ):
                break
            frame = bus.recv(timeout=0.01)
            if (
                frame is not None
                and frame.arbitration_id in _ANGLES
                and frame.is_rx
                and is_standard_frame(frame, 8)
                and math.isfinite(frame.timestamp)
            ):
                frames[frame.arbitration_id].append(frame)
        return frames

    def nearest(self, received_ns: int) -> dict[Side, tuple[AngleGroup, ...]]:
        """每次快照只调用一次。等两臂各组都越过图像时间，最长再等 150 ms。"""
        self._target = received_ns / 1e9
        wait(self._readers.values(), timeout=_MAX_AGE, return_when=FIRST_EXCEPTION)
        self._stop.set()
        frames, samples = {}, {}
        try:
            for side, reader in self._readers.items():
                frames[side] = reader.result()
            for side, groups in frames.items():
                samples[side] = _decode(self._parsers[side], groups, self._target)
        except Exception as exc:
            arm = "左臂" if side == "left" else "右臂"
            raise FeedbackUnavailable(f"{arm}角度采样失败，{exc}") from exc
        return samples


@contextmanager
def angle_capture(configs: Mapping[Side, ArmConfig]) -> Iterator[_AngleCapture]:
    """在两臂接收套接字就绪后交给相机取帧，退出时先停接收再关闭总线。"""
    with ExitStack() as stack:
        try:
            import can

            parsers = {
                side: create_parser(cfg.sdk_profile) for side, cfg in configs.items()
            }
            filters = [
                {"can_id": key, "can_mask": 0x7FF, "extended": False} for key in _ANGLES
            ]
            buses = {
                side: stack.enter_context(
                    can.Bus(
                        interface="socketcan",
                        channel=cfg.channel,
                        ignore_config=True,
                        can_filters=filters,
                    )
                )
                for side, cfg in configs.items()
            }
            capture = _AngleCapture(stack, parsers, buses)
        except Exception as exc:
            raise FeedbackUnavailable(f"无法启动双臂角度采样，{exc}") from exc
        yield capture
