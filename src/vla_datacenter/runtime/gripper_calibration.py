"""左夹爪行程标定与速度校正共用一个任务和串口。"""

import logging
from dataclasses import asdict
from threading import Event, Thread
from typing import Literal
from uuid import uuid4

from vla_datacenter.configs.gripper import (
    TARGET_SPEED_MM_S,
    Calibration,
    GripperConfig,
    GripperConfigChanged,
    GripperConfigSnapshot,
    read_gripper_config_snapshot,
    save_gripper_calibration,
    save_gripper_speed,
)
from vla_datacenter.drivers.gripper.st3215gripper import (
    SPEED_CALIBRATION_LOAD,
    SpeedCalibration,
)
from vla_datacenter.runtime.devices import open_devices
from vla_datacenter.runtime.gripper_worker import create_follower, validate_follower
from vla_datacenter.runtime.resources import Conflict, ResourceManager

_log = logging.getLogger(__name__)


def _speed_issue(config: GripperConfig | None) -> str | None:
    if not config or not config.calibration:
        return "请先完成左夹爪行程标定"
    if config.calibration.max_torque_pct * 10 != SPEED_CALIBRATION_LOAD:
        return "速度校正需要 20% 运行限矩"
    return None


def _configuration() -> tuple[GripperConfigSnapshot | None, str | None]:
    try:
        snapshot = read_gripper_config_snapshot()
    except (OSError, ValueError, RuntimeError):
        return None, "夹爪配置不可读，请检查内容和文件权限"
    if snapshot is None:
        return None, "未配置左夹爪"
    if not snapshot.config.manage_follower:
        return snapshot, "观察模式不允许驱动左夹爪标定"
    return snapshot, None


def _values(config: GripperConfig | None) -> dict | None:
    if not config or not config.calibration:
        return None
    cal = config.calibration
    servo = config.servo_config()
    return {
        "closed_count": cal.closed_count,
        "open_count": cal.open_count,
        "target_open_count": servo.target_open_count,
        "target_open_mm": cal.target_open_mm,
        "grip_count": servo.grip_count,
        "offset_raw": cal.offset_raw,
        "open_mm": cal.open_mm,
    }


class GripperCalibration:
    """当前 Runtime 只保留一份待确认结果，使用任务 ID 区分不同页面的操作。"""

    def __init__(self, resources: ResourceManager):
        self._resources = resources
        self._worker: Thread | None = None
        self._cancel = Event()
        self._state = "idle"
        self._kind = "position"
        self._speed_result: SpeedCalibration | None = None
        self._job_id: str | None = None
        self._error: str | None = None
        self._source: GripperConfigSnapshot | None = None
        self._result: GripperConfig | None = None

    def status(self) -> dict:
        with self._resources.lock:
            snapshot, issue = _configuration()
            config = snapshot.config if snapshot else None
            if self._result and snapshot != self._source:
                issue = "夹爪配置已变更，请放弃本次结果并重新标定"
            if not self._resources.calibrating:
                issue = issue or self._resources.manual_issue()
            return {
                "state": self._state,
                "kind": self._kind,
                "speed": config.speed if config else None,
                "target_speed_mm_s": config.target_speed_mm_s
                if config
                else TARGET_SPEED_MM_S,
                "speed_blocked_reason": _speed_issue(config),
                "speed_result": asdict(self._speed_result)
                if self._state == "saved" and self._speed_result
                else None,
                "job_id": self._job_id,
                "servo_id": config.servo_id if config else None,
                "current": _values(config),
                "result": _values(self._result),
                "error": self._error,
                "blocked_reason": issue,
            }

    def start(
        self, *, confirmed: bool, kind: Literal["position", "speed"] = "position"
    ) -> dict:
        if confirmed is not True:
            raise Conflict("请确认左夹爪空载且整个开合行程无遮挡")
        with self._resources.manual_arm(), self._resources.lock:
            if self._result is not None:
                raise Conflict("请先保存或放弃上次标定结果")
            source, issue = _configuration()
            if issue:
                raise Conflict(issue)
            if kind == "speed" and (reason := _speed_issue(source.config)):
                raise Conflict(reason)
            self._job_id = uuid4().hex
            self._kind = kind
            self._speed_result = None
            self._state = "starting"
            self._source = source
            self._error = None
            self._cancel.clear()
            self._resources.calibrating = True
            self._worker = Thread(
                target=self._run, args=(source,), name="left-gripper-calibration"
            )
            try:
                self._worker.start()
            except RuntimeError:
                self._worker = None
                self._resources.calibrating = False
                self._state = "failed"
                self._error = "无法启动左夹爪标定线程"
                raise
            return self.status()

    def _phase(self, phase: str) -> None:
        with self._resources.lock:
            self._state = phase

    def _measure(self, config: GripperConfig) -> GripperConfig:
        follower = create_follower(config)
        with open_devices(follower):
            before = follower.read()
            validate_follower(before, config, check_calibration=False)
            closed, opened = follower.calibrate(
                on_phase=self._phase, cancelled=self._cancel.is_set
            )
            after = follower.state
            if after is None or after.enabled:
                raise RuntimeError("标定结束后未确认左夹爪失能")
            if after.offset != before.offset:
                raise RuntimeError("标定过程中舵机零点发生变化，请重新标定")
            params = config.calibration.model_dump()
            params.update(
                closed_count=closed, open_count=opened, offset_raw=after.offset
            )
            result = config.model_copy(
                update={"calibration": Calibration.model_validate(params)}
            )
            validate_follower(after, result)
            return result

    def _calibrate_speed(self, source: GripperConfigSnapshot) -> None:
        config = source.config
        follower = create_follower(config)
        with open_devices(follower):
            validate_follower(follower.read(), config)
            result = follower.calibrate_speed(
                config.calibration.target_open_mm,
                config.target_speed_mm_s,
                on_phase=self._phase,
                cancelled=self._cancel.is_set,
            )
            try:
                after = follower.state
                if after is None or after.enabled:
                    raise RuntimeError("速度校正结束后未确认左夹爪失能")
                validate_follower(after, config)
                with self._resources.lock:
                    if self._cancel.is_set():
                        raise InterruptedError("速度校正已停止")
                    save_gripper_speed(source, speed=result.new_speed)
                    self._speed_result = result
            except Exception:
                # 取消或保存失败时，在已失能的舵机上恢复旧速度。
                if follower.state is not None and not follower.state.enabled:
                    follower.set_speed(result.old_speed)
                raise
        _log.info(
            "左夹爪速度校正 %.2f mm，耗时 %.4f s，平均 %.2f mm/s，"
            "目标 %.2f mm/s，触发负载 %d，speed %d → %d",
            result.distance_mm,
            result.elapsed_s,
            result.measured_mm_s,
            config.target_speed_mm_s,
            result.end_load,
            result.old_speed,
            result.new_speed,
        )

    def _run(self, source: GripperConfigSnapshot) -> None:
        error = None
        result = None
        try:
            if self._kind == "speed":
                self._calibrate_speed(source)
            else:
                result = self._measure(source.config)
        except InterruptedError:
            if not self._cancel.is_set():
                error = "左夹爪通信中断，请核对失能状态"
        except Exception as exc:
            _log.exception("左夹爪标定失败，类型 %s", self._kind)
            error = str(exc) or "左夹爪标定失败"
        with self._resources.lock:
            self._resources.calibrating = False
            self._worker = None
            if error:
                self._state, self._error = "failed", error
            elif self._speed_result is not None:
                self._state = "saved"
            elif self._cancel.is_set():
                self._state = "cancelled"
            else:
                self._state, self._result = "ready", result

    def _check_job(self, job_id: str) -> None:
        if job_id != self._job_id:
            raise Conflict("标定任务已变化，请刷新后重试")

    def cancel(self, job_id: str) -> dict:
        with self._resources.lock:
            self._check_job(job_id)
            if not self._resources.calibrating or self._speed_result is not None:
                raise Conflict("标定任务已结束，请刷新查看结果")
            self._cancel.set()
            return self.status()

    def discard(self, job_id: str) -> dict:
        with self._resources.lock:
            self._check_job(job_id)
            if not self._result:
                raise Conflict("没有待确认的标定结果")
            self._state = "idle"
            self._source = self._result = self._job_id = None
            return self.status()

    def save(self, job_id: str) -> dict:
        with self._resources.manual_arm(), self._resources.lock:
            self._check_job(job_id)
            if not self._result or not self._source:
                raise Conflict("没有待确认的标定结果")
            cal = self._result.calibration
            try:
                save_gripper_calibration(
                    self._source,
                    closed_count=cal.closed_count,
                    open_count=cal.open_count,
                    offset_raw=cal.offset_raw,
                )
            except GripperConfigChanged as exc:
                raise Conflict(str(exc)) from exc
            self._state = "saved"
            self._source = self._result = None
            return self.status()

    def close(self) -> None:
        with self._resources.lock:
            self._cancel.set()
            worker = self._worker
        if worker:
            worker.join()
