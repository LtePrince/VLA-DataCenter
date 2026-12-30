"""仅现场运行环境装配。读取共享相机，控制连接与夹爪仅在任务内打开。"""

import math
import os
import time
from contextlib import contextmanager, nullcontext
from pathlib import Path

from vla_datacenter.configs.gripper import load_gripper_config
from vla_datacenter.inputs.cameras.gemini import depth_preview
from vla_datacenter.runtime.arm.readiness import startup_issue
from vla_datacenter.runtime.camera import camera_stream
from vla_datacenter.runtime.motion.control import (
    MARGIN,
    TIMEOUT,
    MotionCancelled,
    MotionControl,
)
from vla_datacenter.runtime.motion.home_config import get_home
from vla_datacenter.utils.control_lock import control_session

from .plan import HOME_TOLERANCE, TARGETS, deviation
from .run import Cancelled, Capture, check_stop


def radians(q):
    return tuple(map(math.radians, q))


def degrees(q):
    return [round(math.degrees(x), 6) for x in q]


def decode(wrist, color, depth):
    import cv2
    import numpy as np

    def image(data):
        img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_UNCHANGED)
        if img is None:
            raise RuntimeError("相机图像解码失败")
        return img

    raw = image(depth.data)
    if (
        raw.ndim != 2
        or raw.dtype != np.uint16
        or image(color.data).shape[:2] != raw.shape
        or image(wrist.data).shape[:2] != (540, 540)
    ):
        raise RuntimeError("相机图像尺寸或深度格式异常")
    return (
        {
            "wrist": wrist.data,
            "color": color.data,
            "depth": depth_preview(depth.data),
            "raw": depth.data,
        },
        {
            "valid_depth": float(np.count_nonzero(raw) / raw.size),
            "device_ns": {
                s.name: str(s.device_ns) if s.device_ns is not None else None
                for s in (wrist, color, depth)
            },
        },
    )


class Hardware:
    demo = False

    def __init__(self, arms, grippers, cameras):
        self.arms = arms
        self.grippers = grippers
        self.cameras = cameras

    def inspect(self):
        home = get_home()
        preview = self.cameras.status()
        try:
            config = load_gripper_config()
            grip = bool(config and config.calibration and config.manage_follower)
        except (OSError, ValueError, RuntimeError):
            grip = False
        mode = None
        at_home = False
        issue = None
        try:
            data = self.arms.read_joints("left")
            mode = data.mode_feedback
            issue = startup_issue(data)
            if data.lock_held is not False:
                issue = "左臂控制锁未释放"
            elif not data.stationary:
                issue = issue or "请等待左臂静止"
            if not issue:
                at_home = (
                    deviation(
                        degrees(j.position_rad for j in data.joints),
                        home.current.home_deg,
                    )
                    <= HOME_TOLERANCE
                )
        except (OSError, RuntimeError, ValueError):
            issue = "未收到有效左臂反馈"
        reason = issue
        if not at_home:
            reason = reason or "请先将左臂回 HOME"
        if not grip:
            reason = reason or "请先配置并标定左夹爪"
        if not (preview["wrist"] and preview["gemini"]):
            reason = reason or preview["error"] or "请开启双相机预览"
        return dict(
            mode=mode,
            at_home=at_home,
            grip=grip,
            preview=preview,
            revision=home.revision,
            home=home.current.home_deg,
            via=home.current.via_deg,
            reason=reason,
            home_reason=issue or ("左臂已在 HOME 附近" if at_home else None),
        )

    def preview(self, enabled):
        self.cameras.set_preview(enabled)

    def reference(self, pose):
        folder = os.environ.get("VLA_CALIBRATION_REFERENCES")
        if not folder or pose not in TARGETS:
            raise FileNotFoundError
        return (Path(folder) / f"{pose}.jpg").read_bytes()

    def image(self, kind):
        frames = self.cameras.frames()
        frame = frames.get("wrist" if kind == "wrist" else "gemini")
        if not frame:
            raise FileNotFoundError
        data = camera_stream(frame, "gemini" if kind == "color" else kind).data
        return depth_preview(data) if kind == "depth" else data

    @contextmanager
    def open(self, job, stop):
        def verify():
            check_stop(stop)
            lease.verify()

        with control_session(self.arms.left.config.channel) as (lease,):
            verify()
            arm = self.arms.create_driver("left")
            arm.open(lease=lease, manual_mode=True)
            try:
                arm.verify_firmware()
                if get_home().revision != job["revision"]:
                    raise RuntimeError("HOME 已更改")
                manual = job["kind"] == "home"
                targets = (
                    [job["home"], job["via"]]
                    if manual
                    else [job["home"], *TARGETS.values()]
                )
                for target in targets:
                    arm.validate_target(radians(target), MARGIN)
                with (
                    nullcontext() if manual else self.grippers.open_follower(verify)
                ) as grip:
                    yield _Left(arm, grip, self.cameras, stop, verify)
            except MotionCancelled as exc:
                raise Cancelled("已停止") from exc
            finally:
                arm.close()


class _Left:
    def __init__(self, arm, grip, cameras, stop, verify):
        self.stop = stop
        self.grip = grip
        self.cameras = cameras
        self.control = MotionControl({"left": arm}, self._verify)
        self.verify = verify

    def _verify(self):
        self.verify()
        if (
            self.control.command_starts
            and time.monotonic() - self.control.command_starts[-1] > TIMEOUT
        ):
            raise RuntimeError("左臂标定控制周期超时")
        if self.grip:
            self.grip.check_feedback()
            if not {"wrist", "gemini"} <= self.cameras.frames().keys():
                raise RuntimeError("标定相机反馈中断")

    def establish(self, home, manual):
        current = self.control.stationary()
        if not manual and deviation(degrees(current["left"]), home) > HOME_TOLERANCE:
            raise RuntimeError("左臂起点已偏离 HOME")
        self.control.establish(current, self.stop)

    def move(self, goal, pose):
        self.control.move_to(radians(goal), self.stop)

    def hold(self):
        tick = time.monotonic()
        actual = self.control.hold(stop=self.stop)
        self.sample = self.control.cached_samples()["left"]
        self.control.pause(tick)
        return degrees(actual["left"])

    def feedback(self):
        return {
            "angle_ns": [round(t * 1e9) for t in self.sample.angle_times],
            "mode": self.sample.mode_feedback,
            "gripper_count": self.grip.sample().state.position,
            "command_deg": degrees(self.control.last_targets["left"]),
        }

    def command_gripper(self, opened):
        return self.grip.calibration_position(opened)

    def capture(self, after):
        frames = self.cameras.frames()
        w, c = frames["wrist"], frames["gemini"]
        if min(w.received_ns, c.received_ns) < after:
            return None
        wrist = camera_stream(w, "wrist")
        color = camera_stream(c, "gemini")
        depth = camera_stream(c, "depth")
        return Capture(
            w.received_ns, c.received_ns, lambda: decode(wrist, color, depth)
        )
