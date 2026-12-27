"""事件直接输出，只有显式周期采样按设备限频。"""

import logging
import time
from collections.abc import Mapping
from copy import deepcopy
from threading import Lock

from vla_datacenter.configs.log import LogConfig

from .writer import LogWriter

_config = LogConfig()
_writer = LogWriter(_config.queue_size)
_writer.setLevel(_config.level)
_lock = Lock()
_last_output: dict[str, float] = {}
# 每台设备只留最近一次有效反馈，供通信中断时引用。
_latest: dict[str, tuple[object, float | None, float]] = {}
_UNSET = object()


def _sample_time(state: object) -> float | None:
    for field in ("timestamp", "status_time"):
        value = (
            state.get(field)
            if isinstance(state, Mapping)
            else getattr(state, field, None)
        )
        if isinstance(value, (int, float)):
            return value
    return None


def _feedback(
    level: int, device: str | None, state: object, sampled_at: float | None
) -> dict:
    """保存设备最近一次有效反馈，显式区分采样时间和日志记录时间。"""
    details = {}
    if state is not _UNSET and state is not None:
        snapshot = deepcopy(state)
        if sampled_at is None:
            sampled_at = _sample_time(snapshot)
        if device:
            with _lock:
                _latest[device] = (snapshot, sampled_at, time.time())
        details["状态"] = snapshot
    elif device and level >= logging.WARNING:
        with _lock:
            previous = _latest.get(device)
        if previous is None:
            return {"状态": "暂无有效反馈"}
        details["上次有效状态"], sampled_at, recorded_at = previous
        if sampled_at is None:
            details["记录时间"] = recorded_at
    elif state is None:
        return {"状态": "暂无有效反馈"}
    if sampled_at is not None:
        details["采样时间"] = sampled_at
    return details


class Logger(logging.LoggerAdapter):
    """支持标准 logging 消息、格式参数、异常堆栈和机械状态。"""

    def isEnabledFor(self, level: int) -> bool:
        return level >= _writer.level and self.logger.isEnabledFor(level)

    def log(
        self,
        level,
        msg,
        *args,
        device: str | None = None,
        state: object = _UNSET,
        before: object = None,
        target: object = None,
        sampled_at: float | None = None,
        _periodic: bool = False,
        **kwargs,
    ) -> None:
        """state 是本次反馈，before、target 是操作前状态和目标。

        sampled_at 为 Unix 秒。传入 device 后，即使周期消息被限频，也更新
        最近反馈。警告或错误未取得状态时，只引用同一设备的上次有效反馈。
        """
        enabled = self.isEnabledFor(level)
        if not enabled and not (device and state is not _UNSET and state is not None):
            return

        details = {"设备": device} if device else {}
        try:
            if before is not None:
                details["操作前"] = deepcopy(before)
            if target is not None:
                details["目标"] = deepcopy(target)
            details.update(_feedback(level, device, state, sampled_at))
        except Exception as exc:
            # 附加字段无法复制时仍输出原消息，避免掩盖控制线程的异常。
            details["状态复制失败"] = type(exc).__name__

        if not enabled:
            return
        if _periodic and device:
            with _lock:
                now = time.monotonic()
                last = _last_output.get(device)
                if last is not None and now - last < _config.state_interval_s:
                    return
                _last_output[device] = now

        extra = dict(kwargs.pop("extra", None) or {})
        extra["details"] = details
        self.logger.log(level, msg, *args, extra=extra, **kwargs)

    def state(
        self, device: str, state: object, *, sampled_at: float | None = None
    ) -> None:
        """由控制循环提交已有反馈，默认每台设备每秒输出一次。"""
        self.log(
            logging.INFO,
            "运行状态",
            device=device,
            state=state,
            sampled_at=sampled_at,
            _periodic=True,
        )

    def flush(self) -> None:
        _writer.flush()


def get_logger(name: str) -> Logger:
    """各模块共享同一输出队列，避免向 root 和 Uvicorn 重复发送事件。"""
    backend = logging.Logger(name, logging.DEBUG)
    backend.addHandler(_writer)
    return Logger(backend)


logger = get_logger("vla_datacenter")


def configure_logging(config: LogConfig) -> None:
    """启动时可选。已经取得的 logger 也使用新配置。"""
    global _config
    _writer.reset(config.queue_size)
    _writer.setLevel(config.level)
    with _lock:
        _config = config
        _last_output.clear()
        _latest.clear()


def shutdown_logging() -> None:
    """排空输出，释放最近反馈。后续调用 logger 可再次启动。"""
    _writer.stop()
    with _lock:
        _last_output.clear()
        _latest.clear()
