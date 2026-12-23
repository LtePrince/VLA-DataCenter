"""回 HOME 前卸力。双臂确认到位后，异步张开左爪并再次卸力。"""

from collections.abc import Callable, Iterator
from contextlib import contextmanager

from vla_datacenter.configs.gripper import GripperConfig, load_gripper_config
from vla_datacenter.drivers.gripper.st3215gripper import ST3215Gripper
from vla_datacenter.runtime.gripper_worker import GripperWorker, create_follower


@contextmanager
def open_home_release(
    check: Callable[[], None],
) -> Iterator["HomeGripper | None"]:
    config = load_gripper_config()
    if not config or not config.manage_follower:
        yield None
        return
    check()
    follower = create_follower(config)
    follower.open()
    try:
        check()
        follower.disable()
        check()
        home = HomeGripper(follower, config)
        try:
            yield home
        finally:
            home.close()
    finally:
        follower.close()


class HomeGripper:
    """在双臂持位循环中轮询，不在回程中发位置指令。"""

    def __init__(self, follower: ST3215Gripper, config: GripperConfig):
        self._follower = follower
        self._config = config
        self._worker: GripperWorker | None = None
        self._finished = False
        self._closed = False

    def step(self, check: Callable[[], None]) -> bool:
        check()
        if self._finished:
            return True
        if self._closed:
            raise RuntimeError("左夹爪回位已中止")
        if self._worker is None:
            worker = GripperWorker(self._follower, self._config, check)
            try:
                worker.start()
            except Exception:
                self._closed = True
                raise
            self._worker = worker
        if self._worker.sample().applied is False:
            self.close()
            self._finished = True
        else:
            self._worker.request(False, 0.1)
        check()
        return self._finished

    def close(self) -> None:
        self._closed = True
        worker, self._worker = self._worker, None
        if worker:
            worker.stop(release=True)
