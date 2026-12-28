"""统一管理影子跟随、回 HOME 与左臂回放。同一时刻只运行一个运动任务。"""

import logging
import time
from collections.abc import Callable
from contextlib import ExitStack
from dataclasses import asdict
from threading import Event, Thread
from typing import Protocol
from uuid import uuid4

from vla_datacenter.runtime.arm import ArmManager
from vla_datacenter.runtime.data import DataManager
from vla_datacenter.runtime.gripper import GripperManager
from vla_datacenter.runtime.resources import Conflict, ResourceManager
from vla_datacenter.types.home import HomeAngles, HomeSnapshot
from vla_datacenter.utils.control_lock import control_session

from .control import MotionCancelled
from .home_config import apply_home, get_home
from .pair import MotionPair
from .replay import ReplayStatus, replay
from .trajectory import PERIOD

_log = logging.getLogger(__name__)
_SHADOW = {
    "off": "已关闭",
    "starting": "正在接管双臂，请保持静止",
    "on": "跟随中",
    "stopping": "正在恢复持位",
}


class MotionSink(Protocol):
    """运动线程只通知生命周期和采样时机，录像端决定是否读取关节快照。"""

    def on_motion_started(self) -> None: ...

    def on_sample(self, snapshot: Callable[[], dict], sample: dict | None) -> None: ...

    def interrupt(self, reason: str) -> None: ...


class MotionManager:
    def __init__(
        self,
        resources: ResourceManager,
        arms: ArmManager,
        grippers: GripperManager,
        sink: MotionSink,
        data: DataManager,
        pair_factory: Callable[[], MotionPair] | None = None,
    ):
        self._resources = resources
        self._arms = arms
        self._grippers = grippers
        self._sink = sink
        self._data = data
        self._pair_factory = pair_factory or (
            lambda: MotionPair(arms=arms, grippers=grippers)
        )
        self._worker: Thread | None = None
        self._halt = Event()
        self._home: HomeSnapshot | None = None
        self._replay = ReplayStatus()
        self._shadow = "off"
        self.connected = False
        self.error: str | None = None

    @property
    def following(self) -> bool:
        return (
            self._shadow == "on"
            and not self.homing
            and self._worker is not None
            and self._worker.is_alive()
            and not self._halt.is_set()
        )

    @property
    def homing(self) -> bool:
        return self._home is not None

    @property
    def replaying(self) -> bool:
        return self._replay.state in ("starting", "running")

    def replay_status(self) -> dict:
        with self._resources.lock:
            status = asdict(self._replay)
            if self.replaying and self._halt.is_set():
                status["state"] = "stopping"
            return status

    def status(self) -> dict:
        with self._resources.lock:
            shadow = self._shadow
            if self._halt.is_set() and shadow != "off":
                shadow = "stopping"
            paused = self.homing and shadow == "on"
            return {
                "sdk_auto_motion_mode": MotionPair.SDK_AUTO_MOTION_MODE,
                "shadow": {
                    "state": shadow,
                    **self._grippers.status(
                        shadow=shadow,
                        homing=self.homing,
                        closed=self._resources.closed,
                    ),
                    "msg": "正在回 HOME，暂停跟随" if paused else _SHADOW[shadow],
                    "busy": paused or shadow in ("starting", "stopping"),
                },
            }

    def get_home(self) -> HomeSnapshot:
        return get_home()

    def set_home(self, angles: HomeAngles, revision: str) -> HomeSnapshot:
        with self._resources.manual_arm():
            return apply_home(angles, revision, resources=self._resources)

    def _check_request(self, session: str | None, confirmed: bool) -> None:
        if confirmed is not True:
            raise Conflict("需要现场明确确认")
        self._resources.check_session(session)
        if self.replaying:
            raise Conflict("请先停止左臂回放")
        if self.homing or (self._worker is not None and self._halt.is_set()):
            raise Conflict("采集台忙，请等待当前操作完成")

    def start_shadow(self, *, confirmed: bool, session: str | None = None) -> None:
        with self._resources.command(), self._resources.lock:
            self._check_request(session, confirmed)
            if self._worker is not None:
                raise Conflict("已经在执行运动任务")
            self._resources.check_locks()
            self._arms.require_ready(align=True)
            self._grippers.require_configured()
            self._launch_pair(None)

    def stop_shadow(self, *, confirmed: bool, session: str | None = None) -> None:
        with self._resources.command(), self._resources.lock:
            self._check_request(session, confirmed)
            if self._shadow not in ("on", "starting"):
                raise Conflict("影子模式未开启")
            self._shadow = "stopping"
            self._halt.set()

    def return_home(
        self,
        *,
        confirmed: bool,
        revision: str,
        resume_shadow: bool = False,
        session: str | None = None,
    ) -> None:
        with self._resources.command(), self._resources.lock:
            self._check_request(session, confirmed)
            if resume_shadow != (self._shadow == "on"):
                raise Conflict("影子模式与回位确认不符，请重新确认")
            if self._worker is not None and not self.following:
                raise Conflict("影子任务已变化，请重新确认")
            self._resources.check_locks()
            home = self.get_home()
            if home.revision != revision:
                raise Conflict("HOME 已更改，请重新确认")
            self._arms.require_ready(
                stationary=resume_shadow, standalone_home=not resume_shadow
            )
            if resume_shadow:
                # 采样时运动线程仍在运行，交付回位请求前再核对一次。
                if not self.following:
                    raise Conflict("影子任务已变化，请重新确认")
                self._home = home
                self.error = None
                self._sink.on_motion_started()
            else:
                self._launch_pair(home)

    def start_replay(self, session_id: str, *, confirmed: bool) -> dict:
        if confirmed is not True:
            raise Conflict("请先确认空爪、首帧接近路径和整段回放的现场条件")
        # 读取轨迹期间允许状态轮询，运动线程接手记录占用和左臂控制锁。
        with self._resources.manual_arm(), ExitStack() as stack:
            frames = stack.enter_context(self._data.load_trajectory(session_id))
            (lease,) = stack.enter_context(
                control_session(self._arms.left.config.channel)
            )
            job = ReplayStatus(
                state="starting",
                job_id=uuid4().hex,
                session_id=session_id,
                total=len(frames),
            )

            def execute() -> None:
                arm = self._arms.create_driver("left")
                arm.open(lease=lease, manual_mode=True)
                try:
                    self.connected = True
                    replay(arm, self._grippers, frames, self._halt, job)
                except MotionCancelled:
                    # 主动停止由统一的运动线程收尾，设备关闭失败仍按故障上报。
                    pass
                finally:
                    arm.close()

            with self._resources.lock:
                self._launch(execute, stack.pop_all().close, job=job)
                return self.replay_status()

    def stop_replay(self, job_id: str) -> dict:
        with self._resources.lock:
            if not self.replaying or self._replay.job_id != job_id:
                raise Conflict("回放任务已结束或已变更，请刷新状态")
            self._halt.set()
            return self.replay_status()

    def _launch_pair(self, home: HomeSnapshot | None) -> None:
        pair = self._pair_factory()
        pair.reserve()

        def execute() -> None:
            pair.open()
            with self._resources.lock:
                if self._halt.is_set():
                    return
                self.connected = True
                self._resources.require_owned()
            if home:
                self._return_home(pair, home)
            elif not self._halt.is_set():
                self._follow(pair)

        self._launch(execute, pair.close, home=home)

    def _launch(
        self,
        execute: Callable[[], None],
        close: Callable[[], None],
        *,
        home: HomeSnapshot | None = None,
        job: ReplayStatus | None = None,
    ) -> None:
        """调用方持有状态锁。成功启动后由运动线程负责关闭已预留的资源。"""
        with ExitStack() as rollback:
            rollback.callback(close)
            worker = Thread(
                target=self._run,
                args=(execute, close, job),
                name="vla-motion",
                daemon=True,
            )
            self._resources.claim_motion(
                self, sides=("left",) if job else ("left", "right")
            )
            self._halt.clear()
            self._home = home
            self._shadow = "off" if home or job else "starting"
            if job:
                self._replay = job
            self._worker = worker
            try:
                worker.start()
            except BaseException:
                self._worker = self._home = None
                self._shadow = "off"
                if job:
                    job.state, job.error = "failed", "回放线程启动失败"
                self._resources.release_motion(self)
                raise
            rollback.pop_all()
        if not job:
            self.error = None
            self._sink.on_motion_started()

    def _return_home(
        self, pair: MotionPair, home: HomeSnapshot, *, resume_shadow: bool = False
    ) -> None:
        if home.revision != self.get_home().revision:
            raise Conflict("连接期间 HOME 已更改，本次操作已取消")
        pair.home(
            home.current.home_deg,
            home.current.via_deg,
            self._halt,
            resume_shadow=resume_shadow,
        )

    def _run(
        self,
        execute: Callable[[], None],
        close: Callable[[], None],
        job: ReplayStatus | None,
    ) -> None:
        error = None
        try:
            try:
                if not self._halt.is_set():
                    execute()
            finally:
                if not job:
                    # 驱动释放可能阻塞，先阻止接收新的回位和录制请求。
                    self._halt.set()
                    self._grippers.publish(None)
                close()
        except Exception as exc:
            if job:
                _log.exception(
                    "左臂回放中断，记录 %s，已发送 %d 帧", job.session_id, job.sent
                )
                error = "左臂或夹爪连接、通信失败"
            else:
                _log.exception("双臂任务中断")
                error = "双臂初始化或通信失败"
            if isinstance(exc, RuntimeError) and str(exc):
                error = str(exc)
        finally:
            with self._resources.lock:
                self.connected = False
                self._shadow = "off"
                self._worker = self._home = None
                self._resources.release_motion(self)
                if job:
                    job.error = error
                    if error:
                        job.state = "failed"
                    elif self._halt.is_set():
                        job.state = "stopped"
                    else:
                        job.state = "completed"
                else:
                    self.error = error
                    self._sink.interrupt(error or "影子模式已中断")

    def _follow(self, pair: MotionPair) -> None:
        pair.prepare_shadow()
        while not self._halt.is_set():
            started = time.monotonic()
            home = self._home
            if home is not None:
                self._grippers.publish(None)
                self._resources.require_owned()
                self._return_home(pair, home, resume_shadow=True)
                with self._resources.lock:
                    self._home = None
                    self._shadow = "starting"
                continue
            pair.step()
            sample = pair.gripper_snapshot
            self._grippers.publish(sample)
            if self._shadow == "starting" and pair.ready:
                with self._resources.lock:
                    # 等待就绪期间可能已收到停止请求，不能覆盖 stopping。
                    if self._shadow == "starting" and not self._halt.is_set():
                        self._shadow = "on"
            self._sink.on_sample(pair.feedback_snapshot, sample)
            self._halt.wait(max(0, started + PERIOD - time.monotonic()))
        pair.finish_shadow()

    def request_stop(self) -> None:
        """供运行环境退出时使用。人工停止走 stop_shadow 或 stop_replay。"""
        self._halt.set()

    def join(self) -> None:
        worker = self._worker
        if worker:
            worker.join()
