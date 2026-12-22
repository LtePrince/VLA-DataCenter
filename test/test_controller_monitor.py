"""进程监视器只接收模拟检查函数，不读取现场进程或访问设备。"""

from threading import Event, current_thread
from time import monotonic

import pytest

from vla_datacenter.drivers.arm.control import ArmBusy
from vla_datacenter.runtime import controller_monitor as monitor
from vla_datacenter.runtime.controller_monitor import ControllerMonitor


def test_first_scan_is_synchronous_then_daemon_scans_and_stops():
    caller = current_thread()
    scanned = Event()
    scans = []

    def check():
        scans.append((current_thread(), monotonic()))
        if len(scans) == 2:
            scanned.set()

    guard = ControllerMonitor(check)
    with pytest.raises(ArmBusy, match="未运行"):
        guard.verify()
    with guard:
        assert scans[0][0] is caller
        guard.verify()
        assert scanned.wait(2)
        worker, second = scans[1]
        assert worker is not caller and worker.daemon
        assert second - scans[0][1] >= 0.19
        guard.verify()
    assert not worker.is_alive()
    with pytest.raises(ArmBusy, match="未运行"):
        guard.verify()


@pytest.mark.parametrize("error", [ArmBusy("旧进程占用"), OSError("无法读取")])
def test_initial_failure_does_not_launch_monitor(error):
    def check():
        raise error

    guard = ControllerMonitor(check)
    with pytest.raises(ArmBusy, match=str(error)), guard:
        pytest.fail("首次检查失败后不能进入控制流程")
    assert guard._thread.ident is None


def test_initial_scan_itself_must_not_expire(monkeypatch):
    now = 1.0
    monkeypatch.setattr(monitor, "monotonic", lambda: now)

    def check():
        nonlocal now
        now += 0.5

    with pytest.raises(ArmBusy, match="超时"), ControllerMonitor(check):
        pytest.fail("过期结果不能启动控制")


@pytest.mark.parametrize("error", [ArmBusy("已发现旧控制程序"), OSError("扫描失败")])
def test_worker_failure_remains_visible_to_every_verification(monkeypatch, error):
    monkeypatch.setattr(monitor, "_INTERVAL", 0.01)
    caller = current_thread()

    def check():
        if current_thread() is not caller:
            raise error

    with ControllerMonitor(check) as guard:
        guard._thread.join(timeout=2)
        assert not guard._thread.is_alive()
        for _ in range(2):
            with pytest.raises(ArmBusy, match=str(error)):
                guard.verify()


@pytest.mark.parametrize("verify_during_scan", [True, False])
def test_late_success_never_revives_expired_result(monkeypatch, verify_during_scan):
    now = 1.0
    monkeypatch.setattr(monitor, "monotonic", lambda: now)
    entered, release = Event(), Event()
    caller = current_thread()

    def check():
        nonlocal now
        if current_thread() is caller:
            now = 1.2
        else:
            entered.set()
            assert release.wait(2)

    with ControllerMonitor(check) as guard:
        try:
            assert entered.wait(2)
            # 扫描尚未返回，上一轮的有效许可仍应立即可查。
            guard.verify()
            now = 1.51
            if verify_during_scan:
                with pytest.raises(ArmBusy, match="超时"):
                    guard.verify()
        finally:
            release.set()
        guard._thread.join(timeout=2)
        assert not guard._thread.is_alive()
        with pytest.raises(ArmBusy, match="超时"):
            guard.verify()


def test_exit_does_not_wait_for_blocked_check(monkeypatch):
    monkeypatch.setattr(monitor, "_INTERVAL", 0.01)
    entered, release = Event(), Event()
    caller = current_thread()

    def check():
        if current_thread() is not caller:
            entered.set()
            assert release.wait(2)

    guard = ControllerMonitor(check)
    try:
        with guard:
            assert entered.wait(2)
        assert guard._thread.is_alive()
        with pytest.raises(ArmBusy, match="未运行"):
            guard.verify()
    finally:
        release.set()
        guard._thread.join(timeout=2)
    assert not guard._thread.is_alive()
