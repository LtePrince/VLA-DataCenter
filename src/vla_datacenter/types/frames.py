from dataclasses import dataclass, field


@dataclass(frozen=True, slots=True)
class StreamFrame:
    """单路图像或视频数据。设备时间戳按纳秒表示，时钟原点由设备决定。"""

    name: str
    encoding: str
    data: bytes = field(repr=False)
    device_ns: int | None = None


@dataclass(frozen=True, slots=True)
class CameraFrame:
    """一次取帧的结果。received_ns 为主机接收时的 Unix 纳秒时间戳。"""

    received_ns: int
    streams: tuple[StreamFrame, ...]
    # 仅供放大预览和手动快照，录制器仍只遍历 streams。
    full_view: StreamFrame | None = None

    def __post_init__(self) -> None:
        if not self.streams:
            raise ValueError("帧组至少需要一路图像")
        if len({s.name for s in self.streams}) != len(self.streams):
            raise ValueError("同一帧组内的流名称不能重复")
