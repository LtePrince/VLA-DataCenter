"""将状态和事件放在同一条 journal 消息里，保留行首级别和异常堆栈。"""

import logging
from collections.abc import Mapping
from dataclasses import fields, is_dataclass
from datetime import datetime
from enum import Enum


def _format(value: object) -> str:
    if is_dataclass(value) and not isinstance(value, type):
        value = {f.name: getattr(value, f.name) for f in fields(value)}
    elif isinstance(value, tuple) and hasattr(value, "_asdict"):
        value = value._asdict()
    if isinstance(value, Mapping):
        return "{" + ", ".join(f"{k}={_format(v)}" for k, v in value.items()) + "}"
    if isinstance(value, (tuple, list)):
        return "[" + ", ".join(map(_format, value)) + "]"
    if isinstance(value, Enum):
        return value.name
    if isinstance(value, bytes):
        return value.hex(" ")
    return str(value)


class StateFormatter(logging.Formatter):
    def __init__(self):
        super().__init__("%(levelname)s:%(name)s: %(message)s%(details)s")

    def format(self, record: logging.LogRecord) -> str:
        parts = []
        try:
            for label, value in getattr(record, "details", {}).items():
                if label in ("采样时间", "记录时间"):
                    value = datetime.fromtimestamp(value).isoformat(
                        timespec="milliseconds"
                    )
                parts.append(f" | {label}={_format(value)}")
        except Exception as exc:
            parts.append(f" | 状态格式化失败={type(exc).__name__}")
        record.details = "".join(parts).replace("\r", r"\r").replace("\n", r"\n")
        return super().format(record)
