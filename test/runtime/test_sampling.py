"""独立检验录制画面的时效、按路去重和时间戳归档。"""

import pytest

from vla_datacenter.runtime.collection.sampling import Sample, validate_frames
from vla_datacenter.types.frames import CameraFrame, StreamFrame


def test_consecutive_samples_reference_existing_frame_until_source_updates():
    frames = {
        "wrist": CameraFrame(
            10,
            (StreamFrame("wrist", "jpeg", b"crop", 8),),
            full_view=StreamFrame("wrist-full", "jpeg", b"full", 8),
        ),
        "gemini": CameraFrame(
            12,
            (
                StreamFrame("gemini", "jpeg", b"rgb", 9),
                StreamFrame("depth", "png", b"raw", 11),
            ),
        ),
    }
    validate_frames(frames, 500_000_010)
    with pytest.raises(RuntimeError, match="画面已过期"):
        validate_frames(frames, 500_000_011)
    last = {}
    first, images = Sample(15, {}, frames, None).encode(last)
    assert images == {
        ("wrist", "10.jpg"): b"crop",
        ("gemini", "12.jpg"): b"rgb",
        ("depth", "12.png"): b"raw",
    }
    assert first["images"]["depth"] == {
        "path": "depth/12.png",
        "received_ns": 12,
        "device_ns": 11,
    }
    second, images = Sample(16, {}, frames, None).encode(last)
    assert images == {}
    assert second["images"] == first["images"]
    wrist = CameraFrame(18, (StreamFrame("wrist", "jpeg", b"new", 17),))
    latest = frames | {"wrist": wrist}
    third, images = Sample(19, {}, latest, None).encode(last)
    assert images == {("wrist", "18.jpg"): b"new"}
    assert third["images"]["wrist"]["path"] == "wrist/18.jpg"
    assert third["images"]["depth"] == first["images"]["depth"]
