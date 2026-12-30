"""仅本机。读指定的采样包，使用模拟设备运行正式标定流程和归档接口。"""

import argparse
import json
import time
from contextlib import asynccontextmanager, contextmanager
from pathlib import Path
from types import SimpleNamespace
from zipfile import ZipFile

import uvicorn
from fastapi import FastAPI

from vla_datacenter.api.calibration import router
from vla_datacenter.configs.home import CAMDOWN
from vla_datacenter.runtime.calibration.archive import IMAGES, Archive
from vla_datacenter.runtime.calibration.manager import CalibrationManager
from vla_datacenter.runtime.calibration.plan import HOME_TOLERANCE, TARGETS, deviation
from vla_datacenter.runtime.calibration.run import Capture, check_stop
from vla_datacenter.runtime.resources import Conflict, ResourceManager


class Demo:
    demo = True

    def __init__(self, pack):
        self.on = True
        self.pose = "P4"
        self.angles = CAMDOWN.home_deg
        self.closed = False
        self.frames = {}
        with ZipFile(pack) as z:
            for item in json.loads(z.read("manifest.json"))["poses"]:
                key = f"P{item['pose_id']}"
                if tuple(item["original"]["joints_deg"]) != TARGETS[key]:
                    raise ValueError("参考角度与本次标定方案不符")
                folder = f"poses/{item['pose']}/"
                self.frames[key] = (
                    {k: z.read(folder + v) for k, v in IMAGES.items()},
                    z.read(folder + "original/wrist_540.jpg"),
                    item["rgbd"],
                )
        if self.frames.keys() != TARGETS.keys():
            raise ValueError("需要六个姿态的样例图像")

    def inspect(self):
        near = deviation(self.angles, CAMDOWN.home_deg) <= HOME_TOLERANCE
        return dict(
            home=CAMDOWN.home_deg,
            via=CAMDOWN.via_deg,
            at_home=near,
            revision="demo-camdown",
            grip=True,
            mode="MOVE_J",
            preview=dict(user_on=self.on, wrist=self.on, gemini=self.on),
            reason=(
                "请先将左臂回 HOME"
                if not near
                else None
                if self.on
                else "请开启双相机预览"
            ),
            home_reason="左臂已在 HOME 附近" if near else None,
        )

    def preview(self, enabled):
        with self.resources.manual_arm():
            self.on = enabled

    def image(self, kind):
        if not self.on:
            raise FileNotFoundError
        return self.frames[self.pose][0][kind]

    def reference(self, pose):
        return self.frames[pose][1]

    @contextmanager
    def open(self, job, stop):
        self.stop = stop
        yield self

    def wait(self, t):
        if self.stop.wait(t):
            check_stop(self.stop)

    def establish(self, home, manual):
        if not manual and not self.inspect()["at_home"]:
            raise Conflict("请先归位")
        self.wait(0.22)
        self.goal = self.angles

    def move(self, goal, pose):
        start = self.angles
        target = self.frames[pose][2]["joints_deg"] if pose else goal
        self.goal = goal
        for n in range(1, 41):
            self.wait(0.02)
            self.angles = [
                round(a + (b - a) * n / 40, 5)
                for a, b in zip(start, target, strict=True)
            ]
        self.pose = pose or "P4"

    def hold(self):
        self.wait(0.02)
        self.at = time.time_ns()
        return self.angles

    def feedback(self):
        return {
            "angle_ns": [self.at] * 4,
            "mode": "MOVE_J",
            "command_deg": self.goal,
            "gripper_count": None,
            "simulated": True,
        }

    def command_gripper(self, opened):
        self.wait(0.7)
        self.closed = not opened
        return True

    def capture(self, after):
        images, _, data = self.frames[self.pose]
        delay = round(data["x3_minus_gemini_receipt_ms"] * 1e6)
        if self.at - abs(delay) < after:
            return None
        color = self.at - max(delay, 0)
        return Capture(
            color + delay,
            color,
            lambda: (
                images,
                {
                    "valid_depth": data["depth_valid_fraction"],
                    "source": "离线样例，时间为模拟值",
                },
            ),
        )


def create_demo(pack, root):
    device = Demo(pack)
    device.resources = ResourceManager()
    manager = CalibrationManager(device.resources, device, Archive(root))

    @asynccontextmanager
    async def lifespan(app):
        try:
            yield {"runtime": SimpleNamespace(pose_calibration=manager)}
        finally:
            manager.stop_event.set()
            manager.join()

    app = FastAPI(lifespan=lifespan, docs_url=None, redoc_url=None, openapi_url=None)
    app.include_router(router)
    return app


if __name__ == "__main__":
    args = argparse.ArgumentParser()
    args.add_argument("pack", type=Path)
    args.add_argument("directory", type=Path)
    args.add_argument("--port", type=int, default=18341)
    opts = args.parse_args()
    uvicorn.run(
        create_demo(opts.pack, opts.directory),
        host="127.0.0.1",
        port=opts.port,
        access_log=False,
    )
