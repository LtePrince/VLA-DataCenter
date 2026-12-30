"""按点提交，只有写完全部图片和元数据的点才会出现在清单中。"""

import csv
import io
import json
import os
import re
import zipfile
from pathlib import Path

from .plan import TARGETS

IMAGES = {
    "wrist": "wrist_540.jpg",
    "color": "color.jpg",
    "depth": "depth_preview.jpg",
    "raw": "depth_mm.png",
}
ID = re.compile(r"CAL-[0-9]{8}-[0-9]{6}-[a-f0-9]{8}")


def encode(data):
    return json.dumps(data, ensure_ascii=False, allow_nan=False, indent=2).encode()


class Archive:
    def __init__(self, root: Path):
        self.root = root

    def folder(self, job_id):
        path = self.root / job_id
        if not ID.fullmatch(job_id) or path.is_symlink():
            raise FileNotFoundError
        return path

    def write(self, record):
        path = self.folder(record["id"])
        path.mkdir(parents=True, exist_ok=True)
        tmp = path / ".pending.json"
        tmp.write_bytes(encode(record))
        os.replace(tmp, path / "manifest.json")

    def save_point(self, record, point, images, samples):
        pose = point["pose"]
        if pose not in TARGETS or set(images) != set(IMAGES):
            raise ValueError("记录或图像不完整")
        path = self.folder(record["id"]) / pose
        path.mkdir()
        for k, name in IMAGES.items():
            (path / name).write_bytes(images[k])
        (path / "capture.json").write_bytes(encode(dict(point, samples=samples)))
        self.write(record)

    def read(self, job_id):
        file = self.folder(job_id) / "manifest.json"
        if file.is_symlink():
            raise FileNotFoundError
        obj = json.loads(file.read_bytes())
        if obj.get("id") != job_id:
            raise FileNotFoundError
        return obj

    def history(self, active_id=None):
        if not self.root.exists():
            return []
        rows = []
        for path in self.root.iterdir():
            if not ID.fullmatch(path.name) or path.name == active_id:
                continue
            try:
                record = self.read(path.name)
            except (OSError, ValueError):
                continue
            if record.get("status") == "running":
                record.update(status="failed", message="服务中断，未收到结束确认")
            rows.append(record)
        return sorted(rows, key=lambda r: r["started"], reverse=True)

    def file(self, job_id, pose, name):
        path = self.folder(job_id) / pose
        if (
            pose not in TARGETS
            or name not in (*IMAGES.values(), "capture.json")
            or path.is_symlink()
            or (path / name).is_symlink()
        ):
            raise FileNotFoundError
        return (path / name).read_bytes()

    def download(self, job_id):
        record = self.read(job_id)
        if record["status"] == "running":
            record.update(status="failed", message="服务中断，未收到结束确认")
        buf = io.BytesIO()
        with zipfile.ZipFile(buf, "w") as z:
            z.writestr("manifest.json", encode(record))
            table = io.StringIO(newline="")
            writer = csv.writer(table)
            writer.writerow(
                ["pose", "joint", "target_deg", "measured_deg", "delta_deg"]
            )
            for p in record["points"]:
                pose = p["pose"]
                for name in (*IMAGES.values(), "capture.json"):
                    z.writestr(f"poses/{pose}/{name}", self.file(job_id, pose, name))
                for i, (t, a, d) in enumerate(
                    zip(p["target"], p["actual"], p["delta"], strict=True), 1
                ):
                    writer.writerow([pose, f"J{i}", t, a, d])
            z.writestr("joints_deg.csv", table.getvalue().encode("utf-8-sig"))
        return buf.getvalue()
