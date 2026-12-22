"""所有测试只使用内存串口与模拟 SDK，不访问现场。"""

import json
import struct
from types import SimpleNamespace

import pytest

from vla_datacenter.configs.gripper import Calibration
from vla_datacenter.drivers.gripper import (
    AgxGripper,
    FollowerGripper,
    Gripper,
    MasterGripper,
    ST3215Gripper,
    agx,
    st3215,
)
from vla_datacenter.runtime import grippers
from vla_datacenter.runtime.grippers import create_gripper_pair


class Clock:
    now = 1000.0

    def time(self):
        return self.now

    monotonic = time

    def sleep(self, dt):
        self.now += dt


class Robot:
    def __init__(self, clock):
        self.clock = clock
        self.msg = SimpleNamespace(mode="angle", value=50, force=0.15, status_code=0xC0)
        self.registrations = 0
        self.delay = 0.001
        self.locked = True

    def check(self):
        if not self.locked:
            raise RuntimeError("失锁")

    def is_connected(self):
        return True

    def has_comm_error(self):
        return False

    def create_master_gripper(self, check):
        return AgxGripper(self, check)

    def init_effector(self, name):
        assert name == "agx_gripper"
        self.registrations += 1
        return self

    def get_gripper_status(self):
        return SimpleNamespace(msg=self.msg, timestamp=self.clock.now - self.delay)


class Link:
    in_waiting = 0
    closed = False
    echo = False
    error = False
    bad_ack = False
    truncate = False
    on_read = None

    def __init__(self):
        self.requests = []
        self.commands = []
        self.profiles = []
        self.reg = bytearray(71)
        for index, value in [
            (3, 2825),
            (11, 4095),
            (31, 21),
            (42, 2200),
            (48, 150),
            (56, 2200),
        ]:
            self.set_word(index, value)
        self.reg[5] = self.reg[40] = 1
        self.reg[62] = 76
        self.reg[63] = 30

    def set_word(self, address, value):
        struct.pack_into("<H", self.reg, address, value)

    def write(self, request):
        assert request[:3] == b"\xff\xff\x01"
        assert sum(request[2:]) % 256 == 255 and len(request) == request[3] + 4
        self.requests.append(request)
        if request[4:6] == bytes((2, 40)):
            assert request[6:-1] == b"\x01"
            data = self.reg[40:41]
        elif request[4:6] == bytes((3, 40)):
            assert request[6:-1] in (b"\x00", b"\x01")
            self.reg[40] = request[6]
            data = b""
        elif request[4] == 2:
            assert request[5:-1] == bytes((3, 68))
            data = self.reg[3:]
            if self.on_read:
                self.on_read()
        else:
            assert request[4] == 3
            address, acc, target, period, speed = struct.unpack("<BBHHH", request[5:-1])
            assert address == 41
            assert (acc, period, speed) in ((5, 0, 100), (100, 0, 3000))
            self.commands.append(target)
            self.profiles.append((acc, period, speed))
            self.reg[41:48] = request[6:-1]
            data = b""
        body = bytes((1, len(data) + 2, int(self.error))) + data
        self.pending = (
            (request if self.echo else b"")
            + b"\xff\xff"
            + body
            + bytes((~sum(body) & 255,))
        )
        if self.truncate or (self.bad_ack and not data):
            self.pending = self.pending[:-1]
        return len(request)

    def read(self, size):
        part, self.pending = self.pending[:size], self.pending[size:]
        return part

    def close(self):
        self.closed = True


@pytest.fixture
def rig(monkeypatch, tmp_path):
    path = tmp_path / "new.json"
    clock = Clock()
    robot = Robot(clock)
    link = Link()
    config = {
        "mode": "follow",
        "port": "/dev/serial/by-id/usb-fake-test",
        "servo_id": 1,
        "calibration": {
            "master_closed_deg": 10,
            "master_open_deg": 90,
            "open_mm": 160,
            "closed_count": 1800,
            "open_count": 2600,
            "max_torque_pct": 15,
            "min_voltage_v": 7,
            "max_voltage_v": 8,
            "offset_raw": 21,
        },
    }
    monkeypatch.setenv("VLA_GRIPPER_CONFIG", str(path))
    monkeypatch.setattr(agx, "time", clock)
    monkeypatch.setattr(grippers, "time", clock)
    monkeypatch.setattr(st3215, "_serial", lambda name: link)

    def make():
        path.write_text(json.dumps(config))
        path.chmod(0o600)
        return create_gripper_pair(robot, robot.check)

    def settled():
        grip = make()
        grip.open()
        for _ in range(127):
            grip.step()
            clock.sleep(0.04)
        assert not link.commands
        return grip

    return SimpleNamespace(
        clock=clock,
        robot=robot,
        link=link,
        config=config,
        make=make,
        settled=settled,
        path=path,
    )


def test_no_config_or_invalid_config_cannot_touch_hardware(monkeypatch, rig):
    monkeypatch.delenv("VLA_GRIPPER_CONFIG")
    assert create_gripper_pair(None, None) is None
    monkeypatch.setenv("VLA_GRIPPER_CONFIG", str(rig.path))
    for key, value in [
        ("master_open_deg", 11),
        ("open_count", 4222),
        ("max_torque_pct", 21),
        ("open_mm", float("nan")),
    ]:
        cal = rig.config["calibration"]
        original, cal[key] = cal[key], value
        with pytest.raises(ValueError):
            rig.make()
        cal[key] = original
    rig.config.pop("calibration")
    with pytest.raises(ValueError):
        rig.make()
    assert not rig.link.requests and not rig.robot.registrations


def test_guard_and_reconfiguration_before_connect(rig):
    grip = rig.make()
    rig.robot.locked = False
    with pytest.raises(RuntimeError, match="失锁"):
        grip.open()
    rig.robot.locked = True
    rig.config["mode"] = "observe"
    rig.make()
    with pytest.raises(RuntimeError, match="已变更"):
        grip.open()
    assert not rig.link.requests and not rig.robot.registrations


def test_observe_only_does_not_enable_or_write_even_after_reopen(rig):
    rig.config.update(mode="observe", calibration=None)
    rig.link.reg[40] = 0
    rig.link.echo = True
    rig.robot.msg.status_code = 0
    grip = rig.settled()
    rig.robot.msg.value = 70
    s = grip.step()
    assert s["master_deg"] == 70 and s["follower_mm"] is None
    assert s["follower_count"] == 2200 and s["follower_offset_raw"] == 21
    assert not s["follower_enabled"] and s["command_count"] is None
    grip.close()
    grip.open()
    grip.close()
    grip.close()
    assert rig.link.closed and rig.robot.registrations == 1 and not rig.link.commands


def test_bounded_follow_after_alignment(rig):
    rig.link.echo = True
    grip = rig.settled()
    rig.robot.msg.value = 55
    s = grip.step()
    assert s["follower_mm"] == 80 and s["command_count"] == 2203
    s.clear()
    assert grip.step()["command_count"] == 2203
    rig.robot.msg.value = 49
    rig.link.set_word(56, 2203)
    rig.clock.sleep(0.04)
    assert grip.step()["command_count"] == 2200
    grip.close()
    assert rig.link.commands == [2203, 2200]
    assert rig.link.profiles == [(5, 0, 100)] * 2


@pytest.fixture
def managed_servo(rig, monkeypatch):
    monkeypatch.setattr(st3215, "time", rig.clock)
    rig.link.reg[40] = 0
    rig.link.reg[62] = 122
    rig.link.set_word(67, 2200)
    servo = ST3215Gripper("sim", 1, rig.robot.check, follow=True, managed=True)
    servo.open()
    try:
        yield servo
    finally:
        servo.close()


@pytest.mark.parametrize("address", [41, 44, 45, 46, 47])
def test_tracking_profile_is_checked_until_release(rig, managed_servo, address):
    servo = managed_servo
    servo.engage(servo.read(), lambda: None)
    servo.move(2210, lambda: None, tracking=True)
    assert rig.link.profiles == [(100, 0, 3000)]
    assert servo.read().goal == 2210
    rig.link.reg[address] ^= 1
    with pytest.raises(RuntimeError, match="运动参数回读异常"):
        servo.read()
    servo.release()
    assert not servo.read().enabled
    with pytest.raises(RuntimeError, match="未接管"):
        servo.move(2220, lambda: None, tracking=True)
    assert rig.link.commands == [2210]


def test_tracking_requires_active_takeover_lock_and_freshness(rig, managed_servo):
    def stale():
        raise RuntimeError("反馈过期")

    servo = managed_servo
    with pytest.raises(RuntimeError, match="未接管"):
        servo.move(2210, lambda: None, tracking=True)
    servo.engage(servo.read(), lambda: None)
    with pytest.raises(RuntimeError, match="反馈过期"):
        servo.move(2210, stale, tracking=True)
    rig.robot.locked = False
    with pytest.raises(RuntimeError, match="失锁"):
        servo.move(2210, lambda: None, tracking=True)
    assert not rig.link.commands


def test_unmanaged_servo_never_uses_tracking_profile(rig):
    pair = rig.make()
    pair.open()
    with pytest.raises(RuntimeError, match="未接管"):
        pair.follower.move(2210, lambda: None, tracking=True)
    pair.close()
    assert not rig.link.commands


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("value", 0.1),
        ("value", 90),
        ("value", float("nan")),
        ("force", float("inf")),
        ("status_code", 0xC8),
        ("status_code", 0x40),
        ("mode", "width"),
    ],
)
def test_invalid_master_fails_closed(rig, field, value):
    grip = rig.settled()
    setattr(rig.robot.msg, field, value)
    with pytest.raises(RuntimeError):
        grip.step()
    assert rig.link.closed and not rig.link.commands
    with pytest.raises(RuntimeError, match="未连接"):
        grip.step()


@pytest.mark.parametrize(
    ("address", "value"),
    [
        (3, 2811),
        (31, 10),
        (33, 1),
        (40, 0),
        (42, 2000),
        (48, 151),
        (56, 2220),
        (60, 180),
        (62, 95),
        (63, 65),
        (66, 1),
    ],
)
def test_servo_faults_refuse_start_without_mutation(rig, address, value):
    rig.link.set_word(address, value)
    with pytest.raises(RuntimeError):
        rig.make().open()
    assert rig.link.closed and not rig.link.commands


@pytest.mark.parametrize(
    "failure", ["timeout", "alarm", "missing", "drift", "stale", "busy"]
)
def test_feedback_required(rig, failure):
    grip = rig.make()
    if failure == "timeout":
        rig.link.truncate = True
    if failure == "alarm":
        rig.link.error = True
    if failure == "missing":
        rig.robot.get_gripper_status = lambda: None
    if failure == "drift":
        rig.robot.msg.value = 55
    if failure == "stale":
        rig.robot.delay = 0.4
    if failure == "busy":
        rig.link.in_waiting = 1
    with pytest.raises(RuntimeError):
        grip.open()
    assert rig.link.closed and not rig.link.commands


@pytest.mark.parametrize(
    "failure", ["lock", "expired", "expired_master", "serial", "loop"]
)
def test_recheck_before_write(rig, failure):
    grip = rig.settled()
    rig.robot.msg.value = 55
    if failure == "lock":
        rig.link.on_read = lambda: setattr(rig.robot, "locked", False)
    if failure == "expired":
        rig.link.on_read = lambda: rig.clock.sleep(0.05)
    if failure == "expired_master":
        rig.robot.delay = 0.15
    if failure == "serial":
        rig.link.set_word(42, 2201)
    if failure == "loop":
        rig.clock.sleep(0.1)
    with pytest.raises(RuntimeError):
        grip.step()
    assert rig.link.closed and not rig.link.commands


def test_no_retransmission_on_lost_ack(rig):
    grip = rig.settled()
    rig.robot.msg.value = 55
    rig.link.bad_ack = True
    with pytest.raises(RuntimeError):
        grip.step()
    with pytest.raises(RuntimeError):
        grip.step()
    assert rig.link.commands == [2203] and rig.link.closed


def test_endpoints_keep_distance(rig):
    cal = Calibration(**rig.config["calibration"])
    assert cal.width(cal.target(cal.master_closed_deg)) == 5
    assert cal.width(cal.target(cal.master_open_deg)) == 155
    with pytest.raises(RuntimeError):
        cal.target(0.1)


def test_inconsistent_sdk_sample_cannot_trigger_motion(rig):
    grip = rig.settled()

    class ChangingFrame:
        timestamp = rig.clock.now - 0.001

        @property
        def msg(self):
            return self

        @property
        def value(self):
            self.timestamp += 0.001
            return 55

        mode = "angle"
        status_code = 0xC0
        force = 0.1

    rig.robot.get_gripper_status = ChangingFrame
    with pytest.raises(RuntimeError):
        grip.step()
    assert rig.link.closed and not rig.link.commands


def test_slave_not_tracking_stops_further_goals(rig):
    grip = rig.settled()
    rig.robot.msg.value = 55
    for _ in range(2):
        grip.step()
        rig.clock.sleep(0.04)
    # 电机滞后时不能继续加目标。即使主端回到死区也不能重置超时。
    for value in (55, 50.6, 55):
        rig.robot.msg.value = value
        assert grip.step()["command_count"] is None
        rig.clock.sleep(0.04)
    with pytest.raises(RuntimeError, match="未跟上.*实测 2200，目标 2206"):
        grip.step()
    assert rig.link.commands == [2203, 2206]
    assert rig.link.closed


@pytest.mark.parametrize("lag", [4, 5, 6])
@pytest.mark.parametrize("direction", [-1, 1])
def test_wait_for_feedback_then_resume_both_directions(rig, lag, direction):
    grip = rig.settled()
    rig.robot.msg.value = 50 + 5 * direction
    for _ in range(2):
        grip.step()
        rig.clock.sleep(0.04)
    goal = 2200 + 6 * direction
    rig.link.set_word(56, goal - lag * direction)
    for _ in range(3):
        assert grip.step()["command_count"] is None
        rig.clock.sleep(0.04)
    assert rig.link.commands == [2200 + 3 * direction, goal]
    # 计时到期时先检查最新实测，已经追上则恢复。
    rig.link.set_word(56, goal - 3 * direction)
    assert grip.step()["command_count"] == goal + 3 * direction
    rig.clock.sleep(0.04)
    assert grip.step()["command_count"] is None
    grip.close()


def test_large_lag_stops_without_waiting(rig):
    grip = rig.settled()
    rig.robot.msg.value = 55
    grip.step()
    rig.clock.sleep(0.04)
    rig.link.set_word(56, 2196)
    with pytest.raises(RuntimeError, match="跟踪偏差过大.*偏差 7"):
        grip.step()
    assert rig.link.closed and rig.link.commands == [2203]


def test_reversal_during_catch_up_uses_latest_input(rig):
    grip = rig.settled()
    rig.robot.msg.value = 55
    for _ in range(2):
        grip.step()
        rig.clock.sleep(0.04)
    assert grip.step()["command_count"] is None
    rig.clock.sleep(0.04)
    rig.robot.msg.value = 48
    assert grip.step()["command_count"] == 2203
    assert rig.link.commands == [2203, 2206, 2203]


def test_file_permissions_and_port(rig):
    rig.make()
    rig.path.chmod(0o666)
    with pytest.raises(RuntimeError, match="权限异常"):
        create_gripper_pair(rig.robot, rig.robot.check)
    rig.config["port"] = "/dev/ttyACM0"
    with pytest.raises(ValueError):
        rig.make()
    assert not rig.link.requests and not rig.robot.registrations


def test_no_spontaneous_motion_after_settling_with_alignment_tolerance(rig):
    rig.robot.msg.value = 50.9  # 9 counts from initial goal, within tolerance
    grip = rig.settled()
    rig.robot.msg.value = 50.5
    grip.step()
    assert not rig.link.commands
    rig.clock.sleep(0.04)
    rig.robot.msg.value = 49
    grip.step()
    assert rig.link.commands == [2197]


def test_independent_grippers_are_lazy_and_observe_cannot_write(rig):
    rig.config.update(mode="observe", calibration=None)
    pair = rig.make()
    master, follower = pair.master, pair.follower
    assert isinstance(master, AgxGripper)
    assert isinstance(follower, ST3215Gripper)
    assert isinstance(master, Gripper) and isinstance(master, MasterGripper)
    assert isinstance(follower, Gripper) and isinstance(follower, FollowerGripper)
    assert not hasattr(master, "move")
    for device in (master, follower):
        with pytest.raises(RuntimeError, match="未连接"):
            device.read()
    assert not rig.robot.registrations and not rig.link.requests
    pair.open()
    assert master.read().angle_deg == 50
    assert follower.read().position == 2200
    with pytest.raises(RuntimeError, match="观察模式"):
        follower.move(2201, lambda: None)
    assert not rig.link.commands
    pair.close()
    for device in (master, follower):
        with pytest.raises(RuntimeError, match="未连接"):
            device.read()


def test_open_serial_failure_also_closes_master(rig, monkeypatch):
    def fail(port):
        raise OSError("串口打开失败")

    monkeypatch.setattr(st3215, "_serial", fail)
    pair = rig.make()
    with pytest.raises(OSError, match="串口打开失败"):
        pair.open()
    with pytest.raises(RuntimeError, match="未连接"):
        pair.master.read()
    assert rig.robot.registrations == 1
    assert not rig.link.requests
    pair.close()
