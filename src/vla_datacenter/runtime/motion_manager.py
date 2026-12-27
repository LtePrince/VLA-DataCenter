"""双臂运动任务和 HOME 配置。每次任务从取得控制权到释放只用一个运动线程。"""

import logging
import time
from collections.abc import Callable
from threading import Event, Thread
from typing import Protocol

from vla_datacenter.drivers.arm.home import HomeAngles, HomeSnapshot
from vla_datacenter.runtime.arm import ArmManager
from vla_datacenter.runtime.gripper_manager import GripperManager
from vla_datacenter.runtime.home import apply_home, get_home
from vla_datacenter.runtime.motion import MotionPair
from vla_datacenter.runtime.resources import Conflict, ResourceManager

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
        pair_factory: Callable[[], MotionPair] | None = None,
    ):
        self._resources = resources
        self._arms = arms
        self._grippers = grippers
        self._sink = sink
        self._pair_factory = pair_factory or (
            lambda: MotionPair(arms=arms, grippers=grippers)
        )
        self._worker: Thread | None = None
        self._halt = Event()
        self._home: HomeSnapshot | None = None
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
            self._launch(None)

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
                self._launch(home)

    def _launch(self, home: HomeSnapshot | None) -> None:
        pair = self._pair_factory()
        worker = Thread(
            target=self._run, args=(pair, home), name="vla-motion", daemon=True
        )
        # 在返回 202 之前排除控制冲突，交给运动线程时不释放再申请。
        self._resources.claim_motion(self)
        try:
            pair.reserve()
            try:
                self._halt.clear()
                self._home = home
                self._shadow = "off" if home else "starting"
                self._worker = worker
                worker.start()
            except BaseException:
                self._worker = self._home = None
                self._shadow = "off"
                pair.close()
                raise
        except BaseException:
            self._resources.release_motion(self)
            raise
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

    def _run(self, pair: MotionPair, home: HomeSnapshot | None) -> None:
        error = None
        try:
            try:
                if self._halt.is_set():
                    return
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
            finally:
                # 驱动释放可能阻塞，先阻止接收新的回位和录制请求。
                self._halt.set()
                self._grippers.publish(None)
                pair.close()
        except Exception as exc:
            _log.exception("双臂任务中断")
            error = (
                str(exc) if isinstance(exc, RuntimeError) else "双臂初始化或通信失败"
            )
        finally:
            with self._resources.lock:
                self.error = error
                self.connected = False
                self._shadow = "off"
                self._worker = self._home = None
                self._resources.release_motion(self)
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
            self._halt.wait(max(0, started + 0.02 - time.monotonic()))
        pair.finish_shadow()

    def request_stop(self) -> None:
        """供运行环境退出时使用。人工停止跟随走 stop_shadow。"""
        self._halt.set()

    def join(self) -> None:
        worker = self._worker
        if worker:
            worker.join()
