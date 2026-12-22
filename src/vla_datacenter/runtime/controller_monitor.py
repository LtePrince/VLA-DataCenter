"""在运动线程外定期检查未使用协作锁的控制程序。"""

from collections.abc import Callable
from threading import Event, Lock, Thread
from time import monotonic
from typing import Self

from vla_datacenter.drivers.arm.control import ArmBusy

_INTERVAL = 0.2
_VALID_FOR = 0.5
_EXPIRED = "旧控制进程检查超时，请重新连接双臂"


class ControllerMonitor:
    """每次连接独立使用。首次扫描同步完成，后续扫描不占用运动线程。"""

    def __init__(self, check: Callable[[], None]):
        self._check = check
        self._stop = Event()
        self._lock = Lock()
        self._last: float | None = None
        self._failure: Exception | None = None
        self._thread = Thread(
            target=self._run, name="vla-controller-monitor", daemon=True
        )

    def __enter__(self) -> Self:
        if self._thread.ident is not None:
            raise RuntimeError("不能重复使用控制进程监视器")
        self._scan()
        self._thread.start()
        return self

    def __exit__(self, *_exc) -> None:
        self._stop.set()
        self._thread.join(timeout=0.1)

    def _scan(self) -> None:
        started = monotonic()
        try:
            self._check()
        except ArmBusy:
            raise
        except Exception as exc:
            raise ArmBusy(f"无法检查旧控制进程，{exc}") from exc

        with self._lock:
            # 上一次许可必须覆盖到本次扫描完成。即使期间无人 verify，
            # 迟到的成功也不能重新放行。首次扫描本身同样限时。
            previous = started if self._last is None else self._last
            if not 0 <= monotonic() - previous < _VALID_FOR:
                raise ArmBusy(_EXPIRED)
            self._last = started

    def _run(self) -> None:
        try:
            while not self._stop.wait(max(0.0, self._last + _INTERVAL - monotonic())):
                self._scan()
        except Exception as exc:
            with self._lock:
                self._failure = exc

    def verify(self) -> None:
        """仅检查已发布的结果，不等待正在进行的扫描。"""
        with self._lock:
            if self._failure is not None:
                raise ArmBusy(str(self._failure)) from self._failure
            if self._stop.is_set() or not self._thread.is_alive():
                raise ArmBusy("旧控制进程监视线程未运行")
            if self._last is None or not 0 <= monotonic() - self._last < _VALID_FOR:
                raise ArmBusy(_EXPIRED)
