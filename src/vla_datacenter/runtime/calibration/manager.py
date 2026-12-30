"""单臂任务独占到硬件和异步保存均已结束。"""

import logging
from copy import deepcopy
from datetime import datetime
from threading import Event, Thread
from uuid import uuid4

from vla_datacenter.runtime.resources import Conflict

from .plan import SPAN, TARGETS, TOLERANCE
from .run import Cancelled, execute


def timestamp():
    return datetime.now().astimezone().isoformat(timespec="milliseconds")


class CalibrationManager:
    following = False
    connected = False

    def __init__(self, resources, device, store):
        self.resources = resources
        self.device = device
        self.store = store
        self.worker = None
        self.stop_event = Event()
        self.job = None

    def status(self, inspect=True):
        with self.resources.lock:
            job = deepcopy(self.job)
            active = self.worker is not None
            busy = self.resources.manual_issue() if not active else None
        checks = self.device.inspect() if inspect and not active else None
        if checks and busy:
            checks.update(reason=busy, home_reason=busy)
        return {
            "demo": self.device.demo,
            "active": active,
            "job": job,
            "checks": checks,
            "preview_pose": self.device.pose if self.device.demo else None,
            "targets": TARGETS,
            "tolerance": TOLERANCE,
            "span": SPAN,
        }

    def start(self, kind, dwell, revision):
        with self.resources.manual_arm():
            checks = self.device.inspect()
            if checks["revision"] != revision:
                raise Conflict("HOME 已更改，请重新确认")
            if issue := checks["home_reason" if kind == "home" else "reason"]:
                raise Conflict(issue)
            stamp = datetime.now().astimezone()
            job_id = f"CAL-{stamp:%Y%m%d-%H%M%S}-{uuid4().hex[:8]}"
            job = {
                "id": job_id,
                "kind": kind,
                "dwell": dwell,
                "started": timestamp(),
                "status": "running",
                "phase": "checking",
                "pose": None,
                "points": [],
                "home": checks["home"],
                "via": checks["via"],
                "revision": revision,
                "grip": "unchanged",
                "message": "",
                "demo": self.device.demo,
                "tolerance": TOLERANCE,
                "span_limit": SPAN,
                "targets": TARGETS,
            }
            worker = Thread(
                target=self._run, args=(job,), name="left-calibration", daemon=True
            )
            with self.resources.lock:
                self.resources.claim_motion(self, sides=("left",))
                self.resources.motion_task = job_id
                self.stop_event.clear()
                self.worker = worker
                self.job = job
                try:
                    worker.start()
                except BaseException:
                    self.worker = self.job = None
                    self.resources.motion_task = None
                    self.resources.release_motion(self)
                    raise
        return self.status(False)

    def stop(self, job_id):
        with self.resources.lock:
            if not self.worker or self.job["id"] != job_id:
                raise Conflict("标定任务已结束或变更")
            self.stop_event.set()
        return self.status(False)

    def join(self):
        worker = self.worker
        if worker:
            worker.join()

    def _run(self, job):
        def update(**kwargs):
            with self.resources.lock:
                job.update(kwargs)

        auto = job["kind"] == "auto"
        status = "completed"
        message = "左臂已归位，左爪已张开" if auto else "左臂已归位，夹爪未操作"
        try:
            if auto:
                self.store.write(job)
            with self.device.open(job, self.stop_event) as rig:
                self.connected = True
                execute(rig, job, self.stop_event, update, self.store)
        except Cancelled:
            status, message = "stopped", "操作员已停止"
        except Exception as exc:
            logging.getLogger(__name__).exception("左臂标定任务中断")
            status, message = (
                "failed",
                (
                    str(exc)
                    if isinstance(exc, RuntimeError)
                    else "设备或文件操作异常，请检查日志"
                ),
            )
        finally:
            self.connected = False
            if status == "completed" and self.stop_event.is_set():
                status, message = "stopped", "操作员已停止"
            ended = timestamp()
            if status != "completed" and job.get("pose"):
                message = f"{job['pose']} · {message}"
            try:
                if auto:
                    # 若在原子保存期间收到停止，保留已提交的最后一组。
                    current = self.store.read(job["id"])
                    update(points=current["points"])
                    self.store.write(
                        dict(job, status=status, message=message, ended=ended)
                    )
            except Exception:
                logging.getLogger(__name__).exception("无法结束标定归档")
                status, message = "failed", "标定记录保存失败，请检查存储目录"
            finally:
                with self.resources.lock:
                    update(status=status, message=message, ended=ended)
                    self.worker = None
                    self.resources.motion_task = None
                    self.resources.release_motion(self)
