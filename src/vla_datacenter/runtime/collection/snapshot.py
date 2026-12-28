"""从现有预览取一帧，按主机接收时间配对两臂 CAN 反馈并在内存打包。"""

import csv
import hashlib
import io
import json
import math
import socket
from datetime import datetime
from typing import Literal
from zipfile import ZipFile

from vla_datacenter.drivers.arm.nero.snapshot import angle_capture
from vla_datacenter.inputs.cameras.gemini import depth_preview
from vla_datacenter.runtime.arm import ArmManager
from vla_datacenter.runtime.camera import CAMERA_SOURCE, CameraManager, camera_stream
from vla_datacenter.types.arm import AngleGroup
from vla_datacenter.types.frames import CameraFrame

SnapshotCamera = Literal["wrist", "gemini", "depth"]


def _images(
    camera: SnapshotCamera, frame: CameraFrame
) -> tuple[dict, dict[str, bytes]]:
    import cv2
    import numpy as np

    stream = camera_stream(frame, "wrist-full" if camera == "wrist" else camera)
    filename = f"{camera}.jpg"
    jpg = depth_preview(stream.data) if camera == "depth" else stream.data
    decoded = cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
    if decoded is None:
        raise RuntimeError("快照图像解码失败")
    height, width = decoded.shape[:2]
    info = {
        "file": filename,
        "width": width,
        "height": height,
        "bytes": len(jpg),
        "received_ns": frame.received_ns,
        "device_ns": stream.device_ns,
        "sha256": hashlib.sha256(jpg).hexdigest(),
    }
    images = {filename: jpg}
    if camera == "depth":
        info["raw_file"] = "depth.png"
        info["raw_unit"] = "mm"
        images["depth.png"] = stream.data
    return info, images


def _arm_data(
    side: str, channel: str, groups: tuple[AngleGroup, ...], stamp: int, writer
) -> dict:
    angles, degrees, frames = [], [], []
    for group in groups:
        delta_ms = round((group.timestamp_s - stamp / 1e9) * 1000, 4)
        frames.append(
            {
                "id": hex(group.can_id),
                "group": group.group,
                "timestamp_s": group.timestamp_s,
                "delta_ms": delta_ms,
                "payload_hex": group.payload.hex(),
            }
        )
        for angle in group.angles:
            angles.append(angle)
            degrees.append(round(math.degrees(angle), 6))
            writer.writerow(
                (
                    side,
                    channel,
                    f"J{len(angles)}",
                    degrees[-1],
                    angle,
                    hex(group.can_id),
                    group.timestamp_s,
                    delta_ms,
                    stamp,
                )
            )
    return {
        "channel": channel,
        "position_rad": angles,
        "position_deg": degrees,
        "can_frames": frames,
    }


def capture_snapshot(
    camera: SnapshotCamera, cameras: CameraManager, arms: ArmManager
) -> tuple[str, bytes]:
    if not cameras.status()[CAMERA_SOURCE[camera]]:
        raise RuntimeError("请先开启预览并等待相机画面")
    # 先监听两臂，再等下一帧。选帧后立即释放接收套接字，编码不占用连接。
    with angle_capture(arms.configs) as capture:
        frame = cameras.next_frame(camera)
        samples = capture.nearest(frame.received_ns)

    stamp = frame.received_ns
    local = datetime.fromtimestamp(stamp / 1e9).astimezone()
    image, files = _images(camera, frame)
    table = io.StringIO(newline="")
    writer = csv.writer(table)
    writer.writerow(
        (
            "arm",
            "channel",
            "joint",
            "position_deg",
            "position_rad",
            "can_id",
            "can_timestamp_s",
            "can_minus_image_received_ms",
            "image_received_ns",
        )
    )
    data = {
        "host": socket.gethostname(),
        "time_local": local.isoformat(timespec="milliseconds"),
        "camera": camera,
        camera: image,
        "source": "每组取最接近图像主机接收时间的 CAN 反馈，未插值，未做硬件同步。",
        "order": [f"J{i}" for i in range(1, 8)],
        "arms": {
            side: _arm_data(side, config.channel, samples[side], stamp, writer)
            for side, config in arms.configs.items()
        },
    }
    buf = io.BytesIO()
    with ZipFile(buf, "w") as archive:
        for name, content in files.items():
            archive.writestr(name, content)
        archive.writestr(
            "joints.json",
            json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False) + "\n",
        )
        archive.writestr("joints.csv", table.getvalue())
    return f"vla-{camera}-{local:%Y%m%d-%H%M%S-%f}.zip", buf.getvalue()
