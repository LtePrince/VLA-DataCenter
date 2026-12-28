"""为一个运动任务持有左右臂连接、控制锁和共享控制器。"""

from contextlib import ExitStack, contextmanager
from threading import Event, RLock
from typing import Final

from vla_datacenter.configs import Side
from vla_datacenter.drivers.arm import Arm, ArmNotReady, ArmSample
from vla_datacenter.drivers.arm.control import ControlLease, control_session
from vla_datacenter.runtime.arm import ArmManager
from vla_datacenter.runtime.gripper import GripperManager

from .control import MotionControl
from .home import HomeController
from .shadow import ShadowController


class MotionPair:
    # 两侧采集连接共用同一策略，模式仅由操作员显式切换。
    SDK_AUTO_MOTION_MODE: Final = False

    def __init__(self, *, arms: ArmManager, grippers: GripperManager):
        self._arm_manager = arms
        self._lock = RLock()
        self._stack = ExitStack()
        self._arms: dict[Side, Arm] = {}
        self._leases: tuple[ControlLease, ...] = ()
        self._fault = False
        self._control = MotionControl(self._arms, self.verify)
        self._shadow = ShadowController(self._control, grippers)
        self._home = HomeController(self._control, grippers)

    @property
    def gripper_snapshot(self) -> dict | None:
        return self._shadow.gripper_snapshot

    @property
    def ready(self) -> bool:
        return not self._fault and self._shadow.ready

    def verify(self) -> None:
        if self._fault or len(self._leases) != 2:
            raise ArmNotReady("双臂未就绪，请重新连接")
        for lease in self._leases:
            lease.verify()

    @contextmanager
    def _operation(self):
        with self._lock:
            try:
                self.verify()
                yield
            except BaseException as exc:
                self._fault = True
                try:
                    self._shadow.close(release=False)
                except Exception as cleanup:
                    # 前端只显示异常正文，卸力失败不能只记入日志。
                    raise ArmNotReady(f"{exc}。夹爪关闭异常，{cleanup}") from exc
                raise

    def reserve(self) -> None:
        """在应答启动请求前取得双锁，运动线程沿用这两个文件描述符。"""
        with self._lock:
            if self._leases:
                raise ArmNotReady("已取得双臂控制锁")
            channels = (arm.channel for arm in self._arm_manager.configs.values())
            self._leases = self._stack.enter_context(control_session(*channels))
            self._fault = False

    def open(self) -> None:
        with self._lock:
            if self._arms:
                raise ArmNotReady("双臂已连接")
            try:
                if not self._leases:
                    self.reserve()
                for side, config in self._arm_manager.configs.items():
                    lease = next(x for x in self._leases if x.channel == config.channel)
                    self._arms[side] = self._connect(side, lease)
                self._control.stationary()
            except BaseException:
                self.close()
                raise

    def _connect(self, side: Side, lease: ControlLease) -> Arm:
        self.verify()
        arm = self._arm_manager.create_driver(side)
        arm.open(lease=lease, manual_mode=not self.SDK_AUTO_MOTION_MODE)
        self._stack.callback(arm.close)
        self.verify()
        arm.verify_firmware()
        self.verify()
        return arm

    def close(self) -> None:
        with self._lock:
            try:
                try:
                    self._shadow.close(release=not self._fault)
                finally:
                    self._stack.close()
            finally:
                self._leases = ()
                self._arms.clear()
                self._control.reset()

    def feedback_snapshot(self) -> dict[Side, ArmSample]:
        """一次获取角度和原始时间戳。控制循环忙时只返回有效的同轮缓存。"""
        if self._lock.acquire(blocking=False):
            try:
                with self._operation():
                    samples = self._control.measure_samples()
            finally:
                self._lock.release()
        else:
            samples = self._control.cached_samples()
            if self._fault:
                raise ArmNotReady("暂无新鲜双臂快照")
        return samples.copy()

    def snapshot(self) -> dict[str, list[float]]:
        return {side: list(s.angles) for side, s in self.feedback_snapshot().items()}

    def prepare_shadow(self) -> None:
        with self._operation():
            self._shadow.prepare(self._arms["right"])

    def step(self) -> None:
        with self._operation():
            self._shadow.step()

    def finish_shadow(self) -> None:
        with self._operation():
            self._shadow.finish()

    def home(
        self,
        home_deg: list[float],
        via_deg: list[float],
        stop: Event,
        *,
        resume_shadow: bool = False,
    ) -> None:
        with self._lock:
            if self._shadow.active != resume_shadow or (
                resume_shadow and not self.ready
            ):
                raise ArmNotReady("影子模式与回位确认不符或尚未就绪")
            with self._operation():
                self._home.execute(
                    home_deg,
                    via_deg,
                    stop,
                    shadow=self._shadow if resume_shadow else None,
                )
