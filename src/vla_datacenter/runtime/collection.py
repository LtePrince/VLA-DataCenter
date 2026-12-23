"""单进程采集台。请求只提交动作，唯一的运动线程拥有双臂及其控制锁。"""

import logging
import math
import os
import time
from contextlib import contextmanager
from threading import Event, Lock, RLock, Thread

from vla_datacenter.configs import Side, get_arms
from vla_datacenter.configs.gripper import gripper_status
from vla_datacenter.drivers.arm.control import observe_control_lock
from vla_datacenter.drivers.arm.feedback import FeedbackUnavailable
from vla_datacenter.drivers.arm.home import HomeConflict, HomeSnapshot
from vla_datacenter.runtime.arm import ArmInitialization, initialize_arm
from vla_datacenter.runtime.arm_mode import ModeChange, change_mode
from vla_datacenter.runtime.cameras import CameraHub
from vla_datacenter.runtime.home import apply_home, get_home
from vla_datacenter.runtime.joints import read_joints
from vla_datacenter.runtime.motion import ALIGNMENT_HINT, MotionPair, aligned
from vla_datacenter.runtime.readiness import startup_issue
from vla_datacenter.runtime.recording import Recording, validate_frames

_log = logging.getLogger(__name__)
_SHADOW = {
    "off": "已关闭",
    "starting": "正在接管双臂，请保持静止",
    "on": "跟随中",
    "stopping": "正在恢复持位",
}
_CONFIRM = {"return_home", "shadow_on", "shadow_off", "stop"}
_GRIP_MAX_AGE_S = 0.1


class Conflict(RuntimeError):
    """动作与采集台当前状态冲突。"""


class CollectionRuntime:
    def __init__(self, cameras=None, pair_factory=MotionPair):
        self._arms = get_arms()
        self.cameras = cameras or CameraHub()
        self._pair_factory = pair_factory
        self._commands = Lock()
        self._lock = RLock()
        self._closed = False
        self._motion: Thread | None = None
        self._connected = False
        self._halt = Event()
        self._home: HomeSnapshot | None = None
        self._shadow = "off"
        self._gripper_sample: dict | None = None
        self._error = None
        self._record: Recording | None = None
        self._saved = 0

    def _controls(self):
        arms = {}
        for side, config in self._arms.items():
            held, pid = observe_control_lock(config.channel)
            arms[side] = {
                "held": held,
                "pid": pid,
                "owned": (self._connected and held is True and pid == os.getpid()),
            }
        return arms

    @contextmanager
    def _manual_arm_slot(self):
        with self._command_slot():
            with self._lock:
                if (
                    self._closed
                    or self._record
                    or self._motion
                    or self._home
                    or self._shadow != "off"
                ):
                    raise Conflict("请先停止采集、影子模式和回 HOME")
            # 单臂操作期间排斥其他指令，同时允许状态轮询。
            yield

    def switch_mode(self, side: Side, command: ModeChange) -> None:
        with self._manual_arm_slot():
            change_mode(side, command)

    def initialize_arm(self, side: Side, command: ArmInitialization) -> None:
        with self._manual_arm_slot():
            initialize_arm(side, command)

    def _follower_grip(self):
        # 运动线程只替换快照引用。状态查询不访问设备，不刷新采样时间。
        sample = self._gripper_sample
        if (
            self._closed
            or self._home
            or self._shadow not in ("starting", "on")
            or not sample
        ):
            return None
        phase = sample.get("follower_phase")
        stamp = sample.get("follower_timestamp")
        width = sample.get("follower_mm")
        load = sample.get("follower_load")
        limit = sample.get("follower_torque_limit")
        if (
            phase not in ("opening", "following", "tightening", "holding")
            or (self._shadow == "starting" and phase != "opening")
            or not isinstance(stamp, (int, float))
            or not 0 <= time.time() - stamp <= _GRIP_MAX_AGE_S
            or not isinstance(width, (int, float))
            or not math.isfinite(width)
            or not isinstance(load, int)
            or not isinstance(limit, int)
        ):
            return None
        return {"width_mm": width, "load": load, "torque_limit": limit, "phase": phase}

    def state(self):
        with self._lock:
            rec = self._record
            shadow_home = self._home is not None and self._shadow == "on"
            if rec:
                state, text = (
                    ("stopping", "正在保存") if rec.closing else ("recording", "采集中")
                )
            elif self._home:
                state, text = "homing", "正在回 HOME"
            elif self._error:
                state, text = "error", "任务中断"
            else:
                state, text = "idle", "待采集"
            return {
                "state": state,
                "text": text,
                "error": self._error,
                "session": rec.id if rec else None,
                "ep": rec.count if rec else 0,
                "ep_saved": self._saved,
                "ep_time": round(time.monotonic() - rec.started, 2) if rec else None,
                "sdk_auto_motion_mode": MotionPair.SDK_AUTO_MOTION_MODE,
                "shadow": {
                    "state": self._shadow,
                    **gripper_status(),
                    "follower_grip": self._follower_grip(),
                    "msg": "正在回 HOME，暂停跟随"
                    if shadow_home
                    else _SHADOW[self._shadow],
                    "busy": shadow_home or self._shadow in ("starting", "stopping"),
                },
                "control": self._controls(),
                "preview": self.cameras.status(),
            }

    def set_home(self, angles, revision):
        with self._commands, self._lock:
            if self._closed or self._motion or self._record:
                raise HomeConflict("请先停止采集、回 HOME 和影子模式")
            return apply_home(angles, revision)

    @contextmanager
    def _command_slot(self):
        # 操作员确认的状态只对当前请求有效，不排队到其他动作完成后执行。
        if not self._commands.acquire(blocking=False):
            raise Conflict("采集台忙，请等待当前操作完成")
        try:
            yield
        finally:
            self._commands.release()

    def action(self, name, session, confirmed, revision=None, resume_shadow=False):
        with self._command_slot():
            with self._lock:
                if self._closed:
                    raise Conflict("采集服务正在关闭")
                if name in _CONFIRM and not confirmed:
                    raise Conflict("需要现场明确确认")
                if (name == "return_home") != (revision is not None):
                    raise Conflict("HOME 版本参数不符合要求")
                if session != (self._record.id if self._record else None):
                    raise Conflict("采集会话已变化，请刷新后重试")
                if resume_shadow and name != "return_home":
                    raise Conflict("只有回 HOME 可请求恢复影子模式")
                if name == "stop":
                    if not self._record or self._record.closing:
                        raise Conflict("没有可停止的采集")
                    self._record.stop()
                    return
                if (
                    self._record
                    or self._home
                    or self._shadow == "stopping"
                    or (self._shadow == "starting" and name != "shadow_off")
                ):
                    raise Conflict("采集台忙，请等待当前操作完成")
                if name == "shadow_off":
                    if self._shadow not in ("on", "starting"):
                        raise Conflict("影子模式未开启")
                    self._shadow = "stopping"
                    self._halt.set()
                    return
                if name in ("shadow_on", "return_home"):
                    if name == "return_home" and resume_shadow != (
                        self._shadow == "on"
                    ):
                        raise Conflict("影子模式与回位确认不符，请重新确认")
                    self._request_motion(name, revision)
                    return
                if name == "start":
                    self._start_recording()
                    return
            # 不在状态锁内等待相机线程退出。
            if name == "preview_on":
                self.cameras.start()
            elif name == "preview_off":
                self.cameras.stop()
            else:
                raise Conflict("操作不受支持")

    def _owned(self):
        if not all(arm["owned"] for arm in self._controls().values()):
            raise Conflict("无法确认本服务持有双臂控制锁")

    def _check_locks(self):
        if self._motion:
            self._owned()
        elif any(arm["held"] is not False for arm in self._controls().values()):
            raise Conflict("双臂控制锁被占用或无法核实")

    def _require_ready(self, *, align: bool = False, stationary: bool = False):
        # 请求时重新被动采样，不能依赖浏览器上次展示的状态。
        snapshots = {}
        labels = {"left": "左臂", "right": "右臂"}
        for side, config in self._arms.items():
            try:
                sample = read_joints(side)
            except FeedbackUnavailable as exc:
                raise Conflict(f"{labels[side]}反馈不可用，{exc}") from exc
            if sample.side != side or sample.channel != config.channel:
                raise Conflict(f"{labels[side]}反馈通道不匹配")
            snapshots[side] = sample
        self._check_locks()
        # 等两臂都返回后再判定时效，以免等待另一臂期间首个快照已过期。
        for side, sample in snapshots.items():
            if issue := startup_issue(sample):
                raise Conflict(f"{labels[side]}{issue}")
            if stationary and any(
                j.velocity_rad_s is None or not abs(j.velocity_rad_s) <= 0.02
                for j in sample.joints
            ):
                raise Conflict(f"请等待{labels[side]}静止且速度反馈正常再回 HOME")
        if align and not aligned(
            tuple(j.position_rad for j in snapshots["left"].joints),
            tuple(j.position_rad for j in snapshots["right"].joints),
        ):
            raise Conflict(ALIGNMENT_HINT)

    def _start_recording(self):
        if self._shadow != "on" or not self._motion or not self._motion.is_alive():
            raise Conflict("请先开启影子模式")
        self._require_ready()
        validate_frames(self.cameras.frames(), time.time_ns())
        record = Recording(get_home().model_dump(mode="json"), self._finished)
        record.start()
        self._error = None
        self._record = record

    def _finished(self, record: Recording):
        with self._lock:
            if record.error:
                self._error = record.error
            else:
                self._saved = record.count
            self._record = None

    def _request_motion(self, name, revision):
        following = name == "return_home" and self._shadow == "on"
        if following:
            if not self._motion or not self._motion.is_alive() or self._halt.is_set():
                raise Conflict("影子任务已变化，请重新确认")
        elif self._motion:
            raise Conflict("已经在执行运动任务")
        self._check_locks()
        home = None
        if name == "return_home":
            home = get_home()
            if home.revision != revision:
                raise Conflict("HOME 已更改，请重新确认")
            self._require_ready(stationary=following)
            if following:
                # 只向已持锁的运动线程交付一次请求，整个回位期间保持忙态。
                self._home = home
                self._error = None
                return
        else:
            self._require_ready(align=True)
            if gripper_status()["gripper_mode"] == "invalid":
                raise Conflict("夹爪配置无效，请检查设备标定和文件权限")
        pair = self._pair_factory()
        worker = Thread(
            target=self._run, args=(pair, home), name="vla-motion", daemon=True
        )
        # 在返回 202 之前排除控制冲突，交给运动线程时不释放再申请。
        pair.reserve()
        try:
            self._halt.clear()
            self._home = home
            self._shadow = "off" if home else "starting"
            self._motion = worker
            worker.start()
        except BaseException:
            self._motion = self._home = None
            self._shadow = "off"
            pair.close()
            raise
        self._error = None

    def _return_home(self, pair, home: HomeSnapshot, *, resume_shadow=False):
        # 连接和固件确认需要时间。发给驱动前再次核对操作员看到的版本。
        if home.revision != get_home().revision:
            raise Conflict("连接期间 HOME 已更改，本次操作已取消")
        pair.home(
            home.current.home_deg,
            home.current.via_deg,
            self._halt,
            resume_shadow=resume_shadow,
        )

    def _run(self, pair: MotionPair, home: HomeSnapshot | None):
        error = None
        try:
            try:
                pair.open()
                with self._lock:
                    self._connected = True
                    self._owned()
                if home:
                    self._return_home(pair, home)
                elif not self._halt.is_set():
                    self._follow(pair)
            finally:
                self._gripper_sample = None
                pair.close()
        except Exception as exc:
            _log.exception("双臂任务中断")
            error = (
                str(exc) if isinstance(exc, RuntimeError) else "双臂初始化或通信失败"
            )
        finally:
            with self._lock:
                if self._record:
                    self._record.stop(error or "影子模式已中断")
                if error:
                    self._error = error
                self._connected = False
                self._shadow = "off"
                self._motion = self._home = None

    def _follow(self, pair):
        pair.prepare_shadow()
        while not self._halt.is_set():
            started = time.monotonic()
            home = self._home
            if home is not None:
                self._gripper_sample = None
                self._owned()
                self._return_home(pair, home, resume_shadow=True)
                with self._lock:
                    self._home = None
                    self._shadow = "starting"
                continue
            pair.step()
            sample = pair.gripper_snapshot
            self._gripper_sample = sample
            if self._shadow == "starting" and pair.ready:
                with self._lock:
                    # 等待就绪期间可能已收到停止请求，不能覆盖 stopping。
                    if self._shadow == "starting" and not self._halt.is_set():
                        self._shadow = "on"
            rec = self._record
            if rec and not rec.closing:
                rec.submit(pair.snapshot(), self.cameras.frames(), sample)
            self._halt.wait(max(0, started + 0.02 - time.monotonic()))
        pair.finish_shadow()

    def close(self):
        with self._commands, self._lock:
            self._closed = True
            rec, motion = self._record, self._motion
            if rec:
                rec.stop("服务退出，采集中断")
            self._halt.set()
        if motion:
            motion.join()
        if rec:
            rec.join()
        self.cameras.stop()
