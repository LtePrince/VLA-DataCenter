"""临时文件上的真实 Linux flock 和 fdinfo，不连接 CAN。"""

import fcntl
import os

import pytest

from vla_datacenter.drivers.arm.control import ArmBusy, control_lock

CHANNEL = "sim_lease"


@pytest.fixture
def lock_path(monkeypatch, tmp_path):
    monkeypatch.setenv("STELLAR_LOCK_DIR", str(tmp_path))
    return tmp_path / f"{CHANNEL}.lock"


@pytest.mark.parametrize("operation", [fcntl.LOCK_UN, fcntl.LOCK_SH])
def test_every_verify_rereads_the_same_fdinfo(lock_path, monkeypatch, operation):
    with control_lock(CHANNEL) as lease:
        calls = []
        pread = os.pread

        def read(fd, size, offset):
            calls.append((fd, offset))
            return pread(fd, size, offset)

        monkeypatch.setattr(os, "pread", read)
        lease.verify()
        lease.verify()
        fcntl.flock(lease.descriptor, operation)
        with pytest.raises(ArmBusy, match="控制锁"):
            lease.verify()
        info = calls[0][0]
        assert calls == [(info, 0)] * 3
        assert info != lease.descriptor
    with pytest.raises(OSError):
        os.fstat(info)


def test_same_process_holding_another_fd_is_not_enough(lock_path):
    with control_lock(CHANNEL) as lease, lock_path.open("r") as other:
        lease.verify()
        fcntl.flock(lease.descriptor, fcntl.LOCK_UN)
        fcntl.flock(other, fcntl.LOCK_EX | fcntl.LOCK_NB)
        with pytest.raises(ArmBusy):
            lease.verify()


def test_replaced_lock_file_rejected_even_if_both_files_locked(lock_path):
    with control_lock(CHANNEL) as original:
        original.verify()
        lock_path.rename(lock_path.with_suffix(".old"))
        with control_lock(CHANNEL) as replacement:
            replacement.verify()
            with pytest.raises(ArmBusy):
                original.verify()


def test_closed_lease_cannot_reuse_new_lease_descriptors(lock_path):
    with control_lock(CHANNEL) as old:
        old.verify()
    with pytest.raises(ArmBusy):
        old.verify()
    with control_lock(CHANNEL) as current:
        assert old.descriptor == current.descriptor
        current.verify()
        with pytest.raises(ArmBusy):
            old.verify()
        current.verify()


@pytest.mark.parametrize("fault", ["empty", "error"])
def test_fdinfo_failure_does_not_reuse_a_previous_result(lock_path, monkeypatch, fault):
    with control_lock(CHANNEL) as lease:
        lease.verify()

        def broken(*args):
            if fault == "error":
                raise OSError("fdinfo read error")
            return b""

        monkeypatch.setattr(os, "pread", broken)
        with pytest.raises(ArmBusy):
            lease.verify()
