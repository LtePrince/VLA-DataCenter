"""左爪串口执行线程。运动循环只提交最新意图并读取不可变快照。"""

import time
from collections.abc import Callable
from threading import Event, Thread
from typing import Literal, NamedTuple

from vla_datacenter.configs.gripper import GripperConfig
from vla_datacenter.drivers.gripper.base import ServoState
from vla_datacenter.drivers.gripper.st3215gripper import (
    MOVE_LOAD_LIMIT_PCT,
    ST3215Gripper,
)
from vla_datacenter.types.st3215 import ServoMode

_POLL = 0.02
_REQUEST_TTL = 0.1
_OPEN_TIMEOUT = 12.0
_RELEASE_LOAD = 50  # 卸力后的首帧可能仍是夹持负载，等负载降至 5% 再张开。


class FollowerSample(NamedTuple):
    state: ServoState
    timestamp: float
    applied: bool | None  # None 等待接管或正在张开，False 已张开，True 已下发夹持


def create_follower(config: GripperConfig) -> ST3215Gripper:
    return ST3215Gripper(config.port, config.servo_id, config.servo_config())


def validate_follower(
    state: ServoState, config: GripperConfig, *, check_calibration: bool = True
) -> None:
    """寻端前允许旧标定已失效，接管和校验新结果时必须匹配。"""
    if state.model != 2825 or state.servo_id != config.servo_id:
        raise RuntimeError("左夹爪型号或 ID 与配置不符")
    if state.fault or state.pending:
        raise RuntimeError(f"左夹爪故障 0x{state.fault:02X} 或有待执行指令")
    if not config.manage_follower:
        return
    cal = config.calibration
    if state.mode != ServoMode.POSITION:
        raise RuntimeError("左夹爪需要位置模式")
    if not cal.min_voltage_v <= state.voltage <= cal.max_voltage_v:
        raise RuntimeError(f"左夹爪电压异常，实测 {state.voltage} V")
    if check_calibration:
        if state.offset != cal.offset_raw or not (
            state.low <= cal.closed_count < cal.open_count <= state.high
        ):
            raise RuntimeError("左夹爪零点偏移或舵机限位与标定不符")
        if config.servo_config().grip_count < state.low:
            raise RuntimeError("全闭位置减 100 格的夹持目标低于舵机限位")


class GripperWorker:
    """一个连接只有一个串口执行者。None 只采样，False 张开，True 抓取。"""

    def __init__(
        self,
        follower: ST3215Gripper,
        config: GripperConfig,
        check: Callable[[], None],
    ):
        self.follower = follower
        self._config = config
        self._check = check
        self._target: tuple[bool | None, float] = (None, 0.0)
        self._wake = Event()
        self._stop = Event()
        self._thread = Thread(target=self._run, name="left-gripper", daemon=True)
        self._error: Exception | None = None
        self._opening_since: float | None = None
        self._during_move: FollowerSample | None = None
        self._applied: bool | None = None
        self._issuing: bool | None = None
        self._opened = False
        self._calibration_position = False
        self._owned = False

    def start(self) -> None:
        # 启动时先取得一帧，保证第一轮双臂控制已有真实的左爪数据。
        self._read()
        self._thread.start()

    def request(self, pressed: bool | None, valid_for: float) -> None:
        if not self._config.manage_follower:
            raise RuntimeError("观察模式禁止写入左夹爪")
        previous = self._target[0]
        self._target = (pressed, time.monotonic() + valid_for)
        if pressed != previous:
            self._wake.set()

    def check(self) -> None:
        if self._error:
            raise RuntimeError(f"左夹爪执行失败，{self._error}") from self._error
        start = self._opening_since
        if start is not None and time.monotonic() - start > _OPEN_TIMEOUT:
            raise RuntimeError("左夹爪张开超时")

    def sample(self) -> FollowerSample:
        self.check()
        if self._opening_since is None:
            self._during_move = None
            return self._latest
        # move 在内部反复 read。只取驱动缓存，新对象首次被看到时才记录时间。
        state = self.follower.state
        old = self._during_move or self._latest
        if state is not None and state is not old.state:
            self._during_move = FollowerSample(state, time.time(), None)
        return self._during_move or self._latest

    def check_feedback(self) -> None:
        """检查串口线程和反馈时效，不在运动循环内访问串口。"""
        sample = self.sample()
        if not 0 <= time.time() - sample.timestamp <= _REQUEST_TTL:
            raise RuntimeError("左夹爪反馈超时")

    def set_target(self, opening: Literal[0, 1]) -> bool:
        """0 夹取，1 张开。首次张开到位后才允许夹取，返回动作是否已执行。"""
        if type(opening) is not int or opening not in (0, 1):
            raise ValueError("左夹爪目标只能为 0 或 1")
        self._check()
        self.check_feedback()
        pressed = opening == 0
        if pressed and not self._opened:
            raise RuntimeError("夹持前必须先完成左夹爪张开")
        self.request(pressed, _REQUEST_TTL)
        applied = self.sample().applied is pressed
        if applied and not pressed:
            self._opened = True
        return applied

    def calibration_position(self, opened: bool) -> bool:
        """空爪标定仅在全闭点与工作开度间定位，不施加额外夹持行程。"""
        self._check()
        self.check_feedback()
        self._calibration_position = True
        self.request(not opened, _REQUEST_TTL)
        return self.sample().applied is (not opened)

    def _position(self, closed: bool) -> None:
        self._applied = None
        self._opening_since = time.monotonic()
        if not self._owned:
            self.follower.initialize()
        if not self._permitted():
            self._opening_since = None
            return
        self._owned = True
        if not self.follower.move(0.0 if closed else 1.0):
            self._owned = False
            raise RuntimeError("左爪定位负载过高，已失能")
        self._applied = closed
        self._read()
        self._opening_since = None

    def wait_for_target(self) -> None:
        """只确认最后一次目标已下发，不等待行程结束或补发动作。"""
        pressed, deadline = self._target
        while pressed is not None:
            self._check()
            if self._sent(pressed):
                return
            if time.monotonic() >= deadline:
                raise RuntimeError("未确认左夹爪目标下发")
            time.sleep(0.002)

    def _sent(self, pressed: bool) -> bool:
        """判断意图是否已下发。张开时只等目标回读，不等行程结束。"""
        self.check()
        if self._issuing is None:
            return self._applied is pressed
        if pressed or self._issuing:
            return False
        # move 等到位期间仍在回读。卸力阶段不能把旧的张开目标当作新指令。
        state = self.follower.state
        if state is None or not state.enabled:
            return False
        validate_follower(state, self._config)
        return (
            state.goal == self._config.servo_config().target_open_count
            and state.load <= MOVE_LOAD_LIMIT_PCT * 10
        )

    def _read(self) -> ServoState:
        state = self.follower.read()
        validate_follower(state, self._config)
        if self._owned:
            if state.torque != self._config.calibration.max_torque_pct * 10:
                raise RuntimeError(f"左夹爪运行限矩发生变化，实测 {state.torque}")
            if not state.enabled:
                raise RuntimeError("左夹爪意外失能")
            if self._calibration_position and self._applied is not None:
                config = self._config.servo_config()
                goal = (
                    config.closed_count if self._applied else config.target_open_count
                )
                if state.goal != goal or abs(state.position - goal) > 3:
                    raise RuntimeError("左夹爪位置偏离标定目标")
        self._latest = FollowerSample(state, time.time(), self._applied)
        return state

    def _permitted(self) -> bool:
        if self._stop.is_set():
            return False
        if self._check() is False:
            raise RuntimeError("双臂控制权丢失")
        if time.monotonic() > self._target[1]:
            raise RuntimeError("左夹爪动作请求已过期")
        return not self._stop.is_set()

    def _open(self, state: ServoState) -> None:
        initial = self._applied is None
        self._applied = None
        self._opening_since = time.monotonic()
        if state.enabled:
            self.follower.disable()
            self._owned = False
            state = self._read()
        while state.load > _RELEASE_LOAD:
            if self._stop.wait(_POLL):
                return
            self.check()
            state = self._read()
        if initial:
            if not self._permitted():
                return
            self.follower.initialize()
        if not self._permitted():
            return
        self._owned = True
        if not self.follower.move(1.0):
            # 驱动已经确认失能，不重复下发。
            self._owned = False
            raise RuntimeError(
                f"左夹爪张开时负载持续超过 {MOVE_LOAD_LIMIT_PCT}%，已失能"
            )
        self._applied = False
        self._read()
        self._opening_since = None

    def _run(self) -> None:
        try:
            while not self._stop.is_set():
                self._wake.wait(_POLL)
                self._wake.clear()
                if self._stop.is_set():
                    break
                state = self._read()
                target = self._target[0]
                if target is None or target == self._applied or not self._permitted():
                    continue
                # 核对控制权期间手柄可能已松开，取最新意图。
                self._issuing = target
                if self._stop.is_set() or target != self._target[0]:
                    self._issuing = None
                    continue
                if self._calibration_position:
                    self._position(target)
                elif target:
                    self.follower.grip()
                    self._applied = True
                    self._read()
                else:
                    self._open(state)
                self._issuing = None
        except Exception as exc:
            self._error = exc

    def disconnect(self) -> None:
        """取消待发动作并关闭独占串口，让阻塞的 move 在下次回读时退出。"""
        self._stop.set()
        self._wake.set()
        try:
            # SerialLink 只等待正在进行的一次串口事务完成。
            self.follower.close()
        except OSError as exc:
            raise RuntimeError(f"关闭左夹爪串口失败，{exc}") from exc
        finally:
            if self._thread.is_alive():
                self._thread.join(timeout=0.1)
            if self._thread.is_alive():
                raise RuntimeError("左夹爪串口关闭后执行线程未退出")

    def stopping(self) -> bool:
        """取消尚未执行的意图，让调用方在 move 返回前继续给双臂发持位目标。"""
        self._stop.set()
        self._wake.set()
        self._thread.join(timeout=0.001)
        self.check()
        return self._thread.is_alive()

    def stop(self, *, release: bool) -> None:
        self._stop.set()
        self._wake.set()
        self._thread.join(timeout=0.1)
        if self._thread.is_alive():
            # 连接由外层上下文关闭，使阻塞的 move 在下次回读时退出。
            raise RuntimeError("左夹爪仍在张开，未确认卸力")
        if release and self._owned:
            self._owned = False
            self.follower.disable()
