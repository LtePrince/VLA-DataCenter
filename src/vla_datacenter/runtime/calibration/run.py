"""六点执行器。运动循环只读缓存，图片编码、深度计算与文件写入在独立线程。"""

import time
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass

from .plan import (
    EXTRA_WAIT,
    HOME_TOLERANCE,
    TARGETS,
    TOLERANCE,
    Window,
    deviation,
    differences,
)


class Cancelled(RuntimeError):
    pass


@dataclass
class Capture:
    wrist_ns: int
    color_ns: int
    # 解码与写入在运动线程之外完成。
    decode: Callable[[], tuple[dict, dict]]


def check_stop(stop):
    if stop.is_set():
        raise Cancelled("操作员已停止")


def _check_home(q, goal):
    if deviation(q, goal) > HOME_TOLERANCE:
        raise RuntimeError("左臂未稳定在 HOME")


def _gripper(rig, opening, home, stop):
    deadline = time.monotonic() + 12
    while True:
        check_stop(stop)
        q = rig.hold()
        _check_home(q, home)
        if rig.command_gripper(opening):
            return
        if time.monotonic() >= deadline:
            raise RuntimeError("左夹爪动作确认超时")


def _save(store, record, point, samples, frame):
    images, extra = frame.decode()
    point = {**point, **extra}
    updated = dict(record, points=[*record["points"], point])
    store.save_point(updated, point, images, samples)
    return updated["points"]


def _capture(rig, record, pose, stop, update, pool, store):
    target = TARGETS[pose]
    dwell = record["dwell"]
    update(phase="settling", remaining=dwell)
    gate = Window(target)
    deadline = time.monotonic() + dwell + EXTRA_WAIT
    samples = []
    after = None
    while True:
        check_stop(stop)
        q = rig.hold()
        stamp = time.monotonic()
        elapsed, metrics = gate.add(stamp, q)
        sample = {"angles_deg": q, "time_ns": time.time_ns(), **rig.feedback()}
        samples.append(sample)
        update(remaining=round(max(0, dwell - elapsed), 2), actual=q, **metrics)
        if stamp >= deadline:
            axis = metrics["axis"]
            if after is not None:
                raise RuntimeError("双相机新帧等待超时")
            raise RuntimeError(
                f"到位超时 · J{axis} 偏差 {metrics['error_deg']:.3f}°，"
                f"目标 {target[axis - 1]:.3f}°，实测 {q[axis - 1]:.3f}°，"
                f"最大波动 {metrics['span_deg']:.3f}°"
            )
        if elapsed < dwell:
            if after is not None:
                update(phase="settling")
            after = None
            continue
        if after is None:
            after = time.time_ns()
            update(phase="capturing")
        frame = rig.capture(after)
        if frame is None:
            continue
        check_stop(stop)

        def match(ns):
            sample = min(samples, key=lambda s: max(abs(t - ns) for t in s["angle_ns"]))
            delta = max(abs(t - ns) for t in sample["angle_ns"])
            if (
                delta > 100_000_000
                or deviation(sample["angles_deg"], target) > TOLERANCE
            ):
                raise RuntimeError("图像缺少对应的有效关节反馈")
            return {**sample, "received_ns": str(ns)}

        wrist = match(frame.wrist_ns)
        color = match(frame.color_ns)
        actual = color["angles_deg"]
        point = {
            "pose": pose,
            "target": target,
            "actual": actual,
            "delta": differences(actual, target),
            "error_deg": deviation(actual, target),
            "span_deg": metrics["span_deg"],
            "stable_s": round(elapsed, 3),
            "wrist": wrist,
            "color": color,
            "offset_ms": round((frame.wrist_ns - frame.color_ns) / 1e6, 3),
        }
        future = pool.submit(_save, store, dict(record), point, samples, frame)
        while not future.done():
            check_stop(stop)
            rig.hold()
        update(points=future.result())
        return


def execute(rig, record, stop, update, store):
    home = record["home"]
    manual = record["kind"] == "home"
    check_stop(stop)
    rig.establish(home, manual)
    if not manual:
        update(phase="closing", grip="closing")
        _gripper(rig, False, home, stop)
        update(grip="closed")
        with ThreadPoolExecutor(max_workers=1, thread_name_prefix="cal-images") as pool:
            for pose, goal in TARGETS.items():
                check_stop(stop)
                update(
                    phase="moving",
                    pose=pose,
                    remaining=None,
                    error_deg=None,
                    axis=None,
                    span_deg=None,
                )
                rig.move(goal, pose)
                _capture(rig, record, pose, stop, update, pool, store)
    check_stop(stop)
    update(
        phase="homing",
        pose=None,
        remaining=None,
        axis=None,
        error_deg=None,
        span_deg=None,
    )
    if manual:
        rig.move(record["via"], None)
    rig.move(home, None)
    _check_home(rig.hold(), home)
    if not manual:
        check_stop(stop)
        update(phase="opening", grip="opening")
        _gripper(rig, True, home, stop)
        update(grip="open")
    check_stop(stop)
