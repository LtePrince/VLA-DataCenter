"""在采样时检查画面，写线程按接收时间去重并组装一条样本。"""

from dataclasses import dataclass

from vla_datacenter.configs import Side
from vla_datacenter.drivers.arm import ArmSample
from vla_datacenter.types.frames import CameraFrame
from vla_datacenter.utils.storage.writer import SampleEntry

FORMATS = {"wrist": "jpeg", "gemini": "jpeg", "depth": "png"}


def validate_frames(frames: dict[str, CameraFrame], now: int) -> None:
    for key, names in (("wrist", {"wrist"}), ("gemini", {"gemini", "depth"})):
        group = frames.get(key)
        if not group or {s.name for s in group.streams} != names:
            raise RuntimeError("三路相机画面不完整")
        if not 0 <= now - group.received_ns <= 500_000_000:
            raise RuntimeError("相机画面已过期")
        for stream in group.streams:
            if stream.encoding != FORMATS[stream.name] or not stream.data:
                raise RuntimeError("相机画面编码异常")


@dataclass(frozen=True, slots=True)
class Sample:
    time_ns: int
    arms: dict[Side, ArmSample]
    frames: dict[str, CameraFrame]
    gripper: dict | None

    def encode(self, last: dict[str, int]) -> SampleEntry:
        """所有样本保留图像引用，连续引用同一帧时只写入一次图像。"""
        images = {}
        files = {}
        for group in self.frames.values():
            for stream in group.streams:
                name = stream.name
                stamp = group.received_ns
                ext = "jpg" if stream.encoding == "jpeg" else "png"
                filename = f"{stamp}.{ext}"
                if last.get(name) != stamp:
                    files[name, filename] = stream.data
                    last[name] = stamp
                images[name] = {
                    "path": f"{name}/{filename}",
                    "received_ns": stamp,
                    "device_ns": stream.device_ns,
                }
        row = {
            "time_ns": self.time_ns,
            "joints": {side: arm.angles for side, arm in self.arms.items()},
            # SDK 原始 Unix 秒。关节反馈依次对应 J1/2、J3/4、J5/6、J7。
            "arm_timestamps": {
                side: {
                    "status_time": arm.status_time,
                    "angle_times": arm.angle_times,
                }
                for side, arm in self.arms.items()
            },
            "images": images,
            "gripper": self.gripper,
        }
        return row, files
