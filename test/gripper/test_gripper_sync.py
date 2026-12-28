"""只向同步策略提供手柄采样和虚拟时间，不创建夹爪或线程。"""

from vla_datacenter.configs.gripper import Trigger
from vla_datacenter.drivers.gripper import MasterSample
from vla_datacenter.runtime.gripper.sync import GripperSync


def sample(deg):
    return MasterSample(timestamp=0, angle_deg=deg, force_n=0, status=0x40)


def test_press_and_release_thresholds_and_strict_delay():
    sync = GripperSync(Trigger(press_deg=12, release_deg=20, release_delay_s=0.5))
    assert sync.update(sample(15), 0) is False
    assert sync.update(sample(12), 1) is True
    assert sync.update(sample(15), 2) is True
    assert sync.update(sample(20), 3) is None
    assert not sync.pressed and sync.release_pending
    assert sync.update(sample(45), 3.5) is None
    assert sync.update(sample(15), 3.501) is False
    assert not sync.release_pending


def test_pressed_again_cancels_pending_release_and_reset_forgets_both():
    sync = GripperSync(Trigger(press_deg=12, release_deg=20))
    assert sync.update(sample(10), 0) is True
    assert sync.update(sample(25), 1) is None
    assert sync.update(sample(10), 1.5) is True
    assert not sync.release_pending
    assert sync.update(sample(15), 3) is True
    sync.reset()
    assert sync.update(sample(15), 4) is False
    assert sync.update(sample(10), 5) is True
    assert sync.update(sample(25), 6) is None
    sync.reset()
    assert sync.update(sample(15), 6.5) is False
    assert not sync.release_pending
