"""仅在拍摄快照期间被动接收双臂角度，按图像的主机接收时间逐组匹配。"""

import math
from collections.abc import Iterator, Mapping
from concurrent.futures import FIRST_EXCEPTION, ThreadPoolExecutor, wait
from contextlib import ExitStack, contextmanager
from threading import Event

from vla_datacenter.configs import ArmConfig, Side
from vla_datacenter.types.arm import AngleGroup
from vla_datacenter.types.nero import MAX_AGE_S
from vla_datacenter.utils.communication.can_link import CANLink, is_standard_frame
from vla_datacenter.utils.protocol.nero_protocol import ANGLE_GROUPS, NeroProtocol

from ..base import FeedbackUnavailable


def _decode(protocol: NeroProtocol, frames, target: float) -> tuple[AngleGroup, ...]:
    groups = []
    for can_id, name in ANGLE_GROUPS.items():
        frame = min(
            frames[can_id], key=lambda f: abs(f.timestamp - target), default=None
        )
        if (
            frame is None
            or not target - MAX_AGE_S <= frame.timestamp <= target + MAX_AGE_S
        ):
            raise FeedbackUnavailable(f"图像前后 150 ms 内缺少 {name} 角度反馈")
        groups.append(protocol.decode_angle(frame))
    return tuple(groups)


class _AngleCapture:
    def __init__(self, stack: ExitStack, protocols, buses):
        self._protocols = protocols
        self._stop = Event()
        self._target: float | None = None
        pool = stack.enter_context(ThreadPoolExecutor(max_workers=2))
        stack.callback(self._stop.set)
        self._readers = {
            side: pool.submit(self._read, bus) for side, bus in buses.items()
        }

    def _read(self, bus: CANLink):
        # 等待相机期间持续排空 SocketCAN 队列，以免相机慢帧时丢失后续反馈。
        frames = {key: [] for key in ANGLE_GROUPS}
        while not self._stop.is_set():
            target = self._target
            if target is not None and all(
                group and group[-1].timestamp >= target for group in frames.values()
            ):
                break
            frame = bus.recv(timeout=0.01)
            if (
                frame is not None
                and frame.arbitration_id in ANGLE_GROUPS
                and frame.is_rx
                and is_standard_frame(frame, 8)
                and math.isfinite(frame.timestamp)
            ):
                frames[frame.arbitration_id].append(frame)
        return frames

    def nearest(self, received_ns: int) -> dict[Side, tuple[AngleGroup, ...]]:
        """每次快照只调用一次。等两臂各组都越过图像时间，最长再等 150 ms。"""
        self._target = received_ns / 1e9
        wait(self._readers.values(), timeout=MAX_AGE_S, return_when=FIRST_EXCEPTION)
        self._stop.set()
        frames, samples = {}, {}
        try:
            for side, reader in self._readers.items():
                frames[side] = reader.result()
            for side, groups in frames.items():
                samples[side] = _decode(self._protocols[side], groups, self._target)
        except Exception as exc:
            arm = "左臂" if side == "left" else "右臂"
            raise FeedbackUnavailable(f"{arm}角度采样失败，{exc}") from exc
        return samples


@contextmanager
def angle_capture(configs: Mapping[Side, ArmConfig]) -> Iterator[_AngleCapture]:
    """在两臂接收套接字就绪后交给相机取帧，退出时先停接收再关闭总线。"""
    with ExitStack() as stack:
        try:
            protocols = {
                side: NeroProtocol(cfg.sdk_profile) for side, cfg in configs.items()
            }
            buses = {
                side: stack.enter_context(CANLink.open(cfg.channel, ANGLE_GROUPS))
                for side, cfg in configs.items()
            }
            capture = _AngleCapture(stack, protocols, buses)
        except Exception as exc:
            raise FeedbackUnavailable(f"无法启动双臂角度采样，{exc}") from exc
        yield capture
