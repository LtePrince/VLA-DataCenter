"""右爪用作回弹扳机，双臂循环采集手柄输入，左爪线程独立执行。"""

import time
from collections.abc import Callable
from contextlib import ExitStack

from vla_datacenter.configs.gripper import (
    REST_TOLERANCE_DEG,
    GripperConfig,
    load_gripper_config,
)
from vla_datacenter.drivers.arm import Arm
from vla_datacenter.drivers.gripper import AgxGripper, MasterSample
from vla_datacenter.drivers.gripper.st3215gripper import ST3215Gripper
from vla_datacenter.runtime.devices import open_devices
from vla_datacenter.runtime.gripper_worker import GripperWorker, create_follower
from vla_datacenter.runtime.home_gripper import HomeGripper

_SETTLE = 5.0  # 双臂柔顺过渡期间不发动作。
_STALE = 0.1


def create_gripper_pair(
    right_arm: Arm, check: Callable[[], None]
) -> "GripperPair | None":
    config = load_gripper_config()
    if config is None:
        return None
    return GripperPair(
        right_arm.create_master_gripper(check), create_follower(config), config, check
    )


class GripperPair:
    def __init__(
        self,
        master: AgxGripper,
        follower: ST3215Gripper,
        config: GripperConfig,
        check: Callable[[], None] | None = None,
    ):
        self.master = master
        self.follower = follower
        self._config = config
        self._check = check or master.check
        self._devices: ExitStack | None = None
        self._worker: GripperWorker | None = None
        self._home: HomeGripper | None = None
        self._ready = False

    @property
    def ready(self) -> bool:
        return self._ready

    def _check_config(self) -> None:
        if self._config != load_gripper_config():
            raise RuntimeError("夹爪配置已变更，请重新连接双臂")

    def _start(self) -> None:
        self._ready = False
        self._pressed = False
        self._release_at: float | None = None
        self._last_action: bool | None = None
        self._started: float | None = None
        self._last_master: MasterSample | None = None
        self._last_step: float | None = None
        worker = GripperWorker(self.follower, self._config, self._check)
        worker.start()
        self._worker = worker

    def open(self) -> None:
        if self._devices is not None:
            raise RuntimeError("夹爪已经打开")
        self._check_config()
        with ExitStack() as stack:
            stack.enter_context(open_devices(self.master, self.follower))
            self.master.wait_for_update(time.time(), time.monotonic() + 0.22)
            self._validate_master(self.master.read())
            self._start()
            self._devices = stack.pop_all()

    def close(self, *, release: bool = True) -> None:
        devices, self._devices = self._devices, None
        worker, self._worker = self._worker, None
        home, self._home = self._home, None
        self._ready = False
        try:
            if worker:
                worker.stop(release=release)
            if home:
                home.close()
        finally:
            if devices:
                devices.close()

    def drain(self, hold: Callable[[], None]) -> None:
        if self._worker:
            while self._worker.stopping():
                hold()

    def pause_for_home(self) -> HomeGripper | None:
        if not self.ready:
            raise RuntimeError("夹爪未就绪，不能暂停跟随回 HOME")
        self._ready = False
        worker, self._worker = self._worker, None
        worker.stop(release=True)
        if self._config.manage_follower:
            self._home = HomeGripper(self.follower, self._config)
        return self._home

    def resume_after_home(self) -> None:
        if self._devices is None or self._worker is not None:
            raise RuntimeError("夹爪未暂停，不能恢复跟随")
        if self._home:
            self._home.close()
            self._home = None
        self._check_config()
        self._start()

    def _validate_master(self, sample: MasterSample) -> None:
        if not 0 <= time.time() - sample.timestamp <= _STALE:
            raise RuntimeError("右夹爪反馈过期")
        if not self._config.manage_follower:
            return
        cal = self._config.calibration
        if sample.status != (0xC0 if cal.master_homed else 0x40):
            raise RuntimeError("右夹爪使能或归零状态与标定不符")
        if not (
            (cal.master_min_deg or cal.master_closed_deg)
            <= sample.angle_deg
            <= cal.master_open_deg
        ):
            raise RuntimeError("右夹爪角度超出标定范围")
        if abs(sample.force_n) > 1:
            raise RuntimeError("右夹爪受力异常")

    def check_before_send(self) -> None:
        """双臂发指令前只检查连接和工作线程，不抢占串口。"""
        try:
            self.master.check()
            self._worker.check()
            if self._last_step is not None:
                gap = time.monotonic() - self._last_step
                if not 0 <= gap <= _STALE:
                    raise RuntimeError(f"夹爪采样间隔 {gap * 1000:.1f} ms")
        except Exception:
            self.close(release=False)
            raise

    def step(self) -> dict:
        if not self._worker:
            raise RuntimeError("夹爪未连接或已暂停")
        try:
            return self._step()
        except Exception:
            # 丢帧或断连不能替操作者松开手柄。
            self.close(release=False)
            raise

    def _step(self) -> dict:
        now = time.monotonic()
        if self._started is None:
            self._check_config()
            self._started = now
        if self._last_step is not None and not 0 <= now - self._last_step <= _STALE:
            raise RuntimeError("夹爪采样间隔超时")
        self._last_step = now
        sample = self.master.read()
        self._validate_master(sample)
        last = self._last_master
        if last and sample.timestamp < last.timestamp:
            raise RuntimeError("右夹爪反馈时间倒退")
        if last and sample.timestamp == last.timestamp and sample != last:
            raise RuntimeError("右夹爪同一时间戳的反馈不一致")
        fresh = last is None or sample.timestamp > last.timestamp
        self._last_master = sample
        state, stamp, applied = self._worker.sample()
        if not self._config.manage_follower:
            self._ready = True
        elif fresh and now - self._started >= _SETTLE:
            self._control(sample, now, opened=applied is False)

        cal = self._config.calibration
        calibrated = (
            cal and cal.offset_raw == state.offset and state.opening is not None
        )
        phase = None
        command = None
        if self._config.manage_follower:
            # 旧采集字段只在首次观察到动作完成回读时记录目标，意图单独保存。
            if applied is not None and applied != self._last_action:
                self._last_action = applied
                command = state.goal
            if not self.ready or applied is None:
                phase = "opening"
            elif not applied:
                phase = "tightening" if self._pressed else "following"
            elif not self._pressed and self._release_at is None:
                phase = "opening"
            elif state.moving or state.speed:
                phase = "tightening"
            else:
                phase = "holding"
        return {
            "mode": self._config.mode,
            "master_timestamp": sample.timestamp,
            "master_deg": sample.angle_deg,
            "master_force_n": sample.force_n,
            "master_status": sample.status,
            "grip_requested": (
                self._pressed if self.ready and self._config.manage_follower else None
            ),
            "release_pending": self._release_at is not None,
            "command_count": command,
            "follower_timestamp": stamp,
            "follower_count": state.position,
            "follower_opening": state.opening if calibrated else None,
            "follower_goal": state.goal,
            "follower_offset_raw": state.offset,
            "follower_mm": cal.open_mm * state.opening if calibrated else None,
            "follower_enabled": state.enabled,
            "follower_torque_limit": state.torque,
            "follower_load": state.load,
            "follower_load_reverse": state.load_reverse,
            "follower_current_raw": state.current,
            "follower_phase": phase,
            "follower_voltage_v": state.voltage,
            "follower_temperature_c": state.temperature,
        }

    def _control(self, sample: MasterSample, now: float, *, opened: bool) -> None:
        spring = self._config.master_spring
        trigger = self._config.trigger
        angle = sample.angle_deg

        def check():
            self._validate_master(sample)

        self.master.spring(spring.command_deg, spring.force_n, check)
        if not self.ready:
            # 启动、重连和 HOME 后均须先松手。等待期间不记忆捏合动作。
            if abs(angle - spring.rest_deg) > REST_TOLERANCE_DEG:
                return
            self._ready = opened
        elif angle <= trigger.press_deg:
            self._pressed = True
            self._release_at = None
        elif self._pressed and angle >= trigger.release_deg:
            self._pressed = False
            self._release_at = now + trigger.release_delay_s

        # 松手计时期间只回读，清除尚未执行的抓取，已夹住的物体继续保持。
        if self._release_at is not None and now > self._release_at:
            self._release_at = None
        target = self._pressed if self._release_at is None else None
        # 每个新反馈只刷新最新意图的有效期，写指令由执行线程按变化触发。
        self._worker.request(target, _STALE - (time.time() - sample.timestamp))
