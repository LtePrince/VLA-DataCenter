"""管理当前进程的操作互斥、任务占用及 CAN 协作锁的核验。"""

import os
from collections.abc import Iterator
from contextlib import contextmanager
from threading import Lock, RLock
from typing import Protocol

from vla_datacenter.configs import Side, get_arms
from vla_datacenter.utils.control_lock import observe_control_lock

_BUSY = "采集台忙，请等待当前操作完成"


class Conflict(RuntimeError):
    """操作与当前设备或任务状态冲突。"""


class MotionOwner(Protocol):
    """只有已稳定跟随的任务允许并行预览和录制。"""

    @property
    def connected(self) -> bool: ...

    @property
    def following(self) -> bool: ...


class ResourceManager:
    def __init__(self) -> None:
        self.configs = get_arms()
        self._commands = Lock()
        self.lock = RLock()
        self.closed = False
        self.calibrating = False
        self.motion_task: str | None = None
        self._motion: MotionOwner | None = None
        self._motion_sides: tuple[Side, ...] = ()
        self._session: str | None = None

    @contextmanager
    def command(self) -> Iterator[None]:
        # 现场确认仅对当下状态有效，不能排队到下一项任务。
        if not self._commands.acquire(blocking=False):
            raise Conflict(_BUSY)
        try:
            if self.closed:
                raise Conflict("采集服务正在关闭")
            yield
        finally:
            self._commands.release()

    @contextmanager
    def shutdown(self) -> Iterator[None]:
        # 与运动线程的一次就绪判定互斥。通知完成后释放锁，再等待线程退出。
        with self._commands, self.lock:
            self.closed = True
            yield

    @contextmanager
    def manual_arm(self) -> Iterator[None]:
        with self.command():
            with self.lock:
                if issue := self.manual_issue():
                    raise Conflict(issue)
            # 单臂操作期间保留命令互斥，允许状态轮询。
            yield

    def manual_issue(self) -> str | None:
        """在状态锁内判断人工操作与后台任务是否冲突。"""
        if self.closed:
            return "采集服务正在关闭"
        if self.calibrating:
            return "左夹爪正在标定"
        if self.motion_task:
            return "左臂标定任务进行中"
        if self._session is not None or self._motion is not None:
            return "请先停止采集、影子模式、回 HOME 或左臂回放"
        return None

    def check_session(self, session: str | None, *, stopping: bool = False) -> None:
        if session != self._session:
            raise Conflict("采集会话已变化，请刷新后重试")
        if not stopping and self._session is not None:
            raise Conflict(_BUSY)

    def claim_recording(self, session: str) -> None:
        if self._session is not None or not self.following:
            raise Conflict("影子任务已变化，请重新确认")
        self._session = session

    def release_recording(self, session: str) -> None:
        if self._session != session:
            raise RuntimeError("采集会话与资源持有者不符")
        self._session = None

    @property
    def following(self) -> bool:
        return self._motion is not None and self._motion.following

    def require_shareable(self) -> None:
        if self._motion is not None and not self.following:
            raise Conflict(_BUSY)

    def claim_motion(
        self, owner: MotionOwner, *, sides: tuple[Side, ...] = ("left", "right")
    ) -> None:
        if self.calibrating or self._motion is not None or self._session is not None:
            raise Conflict(_BUSY)
        self._motion = owner
        self._motion_sides = sides

    def release_motion(self, owner: MotionOwner) -> None:
        if self._motion is not owner:
            raise RuntimeError("运动任务与资源持有者不符")
        self._motion = None
        self._motion_sides = ()

    def controls(self) -> dict:
        with self.lock:
            connected = self._motion is not None and self._motion.connected
            arms = {}
            for side, config in self.configs.items():
                held, pid = observe_control_lock(config.channel)
                arms[side] = {
                    "held": held,
                    "pid": pid,
                    "owned": connected
                    and side in self._motion_sides
                    and held is True
                    and pid == os.getpid(),
                }
            return arms

    def require_owned(self) -> None:
        if not all(arm["owned"] for arm in self.controls().values()):
            raise Conflict("无法确认本服务持有双臂控制锁")

    def require_free(self) -> None:
        for config in self.configs.values():
            if observe_control_lock(config.channel)[0] is not False:
                raise Conflict(f"{config.channel} 控制锁被占用或状态未知")

    def check_locks(self) -> None:
        if self.calibrating:
            raise Conflict("左夹爪正在标定")
        if self._motion is not None:
            self.require_shareable()
            self.require_owned()
        else:
            self.require_free()
