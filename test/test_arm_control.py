import fcntl
import json
import os

import pytest

from vla_datacenter.cli.main import main
from vla_datacenter.drivers.arm import ArmBusy, NeroArm
from vla_datacenter.drivers.arm.control import control_lock
from vla_datacenter.runtime.arm import check_control

CHANNEL = "can_test"


def test_control_locked_before_connect_until_disconnect(robot, tmp_path, monkeypatch):
    path = tmp_path / f"{CHANNEL}.lock"

    def assert_exclusive():
        with path.open() as f:
            assert json.load(f)["pid"] == os.getpid()
            with pytest.raises(BlockingIOError):
                fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)

    def connect():
        assert_exclusive()
        robot.connected = True

    monkeypatch.setattr(robot, "connect", connect)
    monkeypatch.setattr(robot, "disconnect", assert_exclusive)
    assert check_control(CHANNEL, "v111") == tuple(robot.angles)
    assert not robot.sent
    with path.open() as f:
        fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)


def test_stellar_lock_blocks_connect_and_cli(robot, tmp_path):
    with (tmp_path / f"{CHANNEL}.lock").open("w") as existing:
        fcntl.flock(existing, fcntl.LOCK_EX)
        existing.write('{"who": "follower_mit.py"}')
        existing.flush()
        with pytest.raises(ArmBusy, match="follower_mit"):
            check_control(CHANNEL, "v111")
        assert main(["arm", "check", "--channel", CHANNEL, "--firmware", "v111"]) == 3
    assert not robot.connected and not robot.sent and not robot.reads


def test_failed_connection_releases_lock(robot, monkeypatch):
    def connect():
        robot.connected = True
        raise OSError("CAN down")

    monkeypatch.setattr(robot, "connect", connect)
    with pytest.raises(OSError, match="CAN down"):
        NeroArm(CHANNEL, firmware="v111").open()
    assert not robot.connected
    with control_lock(CHANNEL):
        pass


def test_cli_check_never_sends_a_motion_command(robot, capsys):
    assert main(["arm", "check", "--channel", CHANNEL, "--firmware", "v111"]) == 0
    assert json.loads(capsys.readouterr().out)["result"] == "control_checked"
    assert not robot.connected and not robot.sent


@pytest.mark.parametrize("channel", ["", "../can0", "can0/other", "can0 "])
def test_reject_invalid_lock_paths(channel, robot):
    with pytest.raises(ValueError):
        check_control(channel, "v111")
    assert not robot.connected
