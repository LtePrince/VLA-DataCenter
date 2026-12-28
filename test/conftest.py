"""不依赖物理设备或 SDK 的 NERO 测试替身。"""

from enum import IntEnum
from types import SimpleNamespace

import pytest


@pytest.fixture
def make_motion_pair():
    # 独立的链路和协议测试无需加载机械臂、夹爪运行时。
    from vla_datacenter.runtime.arm import ArmManager
    from vla_datacenter.runtime.gripper import GripperManager
    from vla_datacenter.runtime.motion import MotionPair
    from vla_datacenter.runtime.resources import ResourceManager

    # 在各测试安装好虚拟通道和配置后再创建管理器。
    def create():
        return MotionPair(arms=ArmManager(ResourceManager()), grippers=GripperManager())

    return create


class Clock:
    now = 1000.0

    def time(self):
        return self.now

    monotonic = time

    def sleep(self, seconds):
        self.now += seconds


class ModeFeedback(IntEnum):
    MOVE_J = 1
    MOVE_MIT = 6
    UNKNOWN = 255


class FakeNero:
    ARM_STATUS = SimpleNamespace(
        ArmStatus=SimpleNamespace(NORMAL=0),
        CtrlMode=SimpleNamespace(CAN_CTRL=1),
        TeachingState=SimpleNamespace(DISABLED=0),
        MotionStatus=SimpleNamespace(
            REACH_TARGET_POS_SUCCESSFULLY=0, REACH_TARGET_POS_FAILED=1
        ),
        ModeFeedback=ModeFeedback,
    )

    def __init__(self):
        self.clock = Clock()
        self.connected = False
        self.version = "1.11"
        self.send_bus = SimpleNamespace(send=lambda *args: None)
        self._ctx = SimpleNamespace(get_comm=lambda: self)
        self.angles = [-0.31, 0.4, 0.7, 0.12, -0.5, 0.22, -0.14]
        self.status = SimpleNamespace(
            ctrl_mode=1,
            arm_status=0,
            err_code=0,
            teach_status=0,
            mode_feedback=1,
            motion_status=0,
        )
        self.foc = [0x40] * 7
        self.sent = []
        self.reads = 0
        self.auto_mit = True
        self.group_delay = 0.0

    def connect(self):
        self.connected = True

    def disconnect(self):
        self.connected = False

    def is_connected(self):
        return self.connected

    def has_comm_error(self):
        return False

    def get_firmware(self, **kwargs):
        return {"software_version": self.version}

    def get_config(self):
        return {"joint_limits": {f"joint{i}": (-1.5, 1.5) for i in range(1, 8)}}

    def get_arm_status(self):
        self.reads += 1
        return SimpleNamespace(msg=self.status, timestamp=self.clock.time())

    @property
    def _parser(self):
        packet = SimpleNamespace(timestamp=self.clock.time())
        return SimpleNamespace(
            joint_12=packet,
            joint_34=SimpleNamespace(timestamp=self.clock.time() - self.group_delay),
            joint_56=packet,
            joint_7=packet,
        )

    def get_joint_angles(self):
        return SimpleNamespace(msg=self.angles, timestamp=self.clock.time())

    def get_driver_states(self, j):
        return SimpleNamespace(
            msg=SimpleNamespace(foc_status_code=self.foc[j - 1]),
            timestamp=self.clock.time(),
        )

    def set_auto_set_motion_mode_enabled(self, enabled):
        self.auto_mit = enabled

    def get_auto_set_motion_mode_enabled(self):
        return self.auto_mit

    def move_mit(self, **command):
        assert self.connected
        self.sent.append(command)
        if self.auto_mit:
            self.status.mode_feedback = 6


@pytest.fixture
def robot(monkeypatch, tmp_path):
    from vla_datacenter.drivers.arm.nero import sdk, state
    from vla_datacenter.runtime.arm import hold
    from vla_datacenter.utils import control_lock as control

    device = FakeNero()
    monkeypatch.setenv("STELLAR_LOCK_DIR", str(tmp_path))
    monkeypatch.setattr(control, "_PROC", tmp_path)
    monkeypatch.setattr(sdk, "_create_robot", lambda *args: device)
    monkeypatch.setattr(state, "time", device.clock)
    monkeypatch.setattr(hold, "time", device.clock)
    return device
