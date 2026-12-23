from dataclasses import dataclass

import pytest

from vla_datacenter.runtime.devices import open_devices


@dataclass
class FakeDriver:
    name: str
    events: list[str]
    fail: bool = False

    def open(self) -> None:
        self.events.append(f"open {self.name}")
        if self.fail:
            raise OSError(self.name)

    def close(self) -> None:
        self.events.append(f"close {self.name}")


def test_devices_only_open_in_scope_and_close_in_reverse_order() -> None:
    events = []
    devices = open_devices(FakeDriver("arm", events), FakeDriver("camera", events))
    assert events == []

    with devices:
        assert events == ["open arm", "open camera"]
    assert events == ["open arm", "open camera", "close camera", "close arm"]


def test_failed_connection_releases_previous_devices() -> None:
    events = []
    with pytest.raises(OSError, match="gripper"):
        with open_devices(
            FakeDriver("arm", events),
            FakeDriver("gripper", events, fail=True),
            FakeDriver("camera", events),
        ):
            pytest.fail("设备连接失败时不应开始采集")
    assert events == ["open arm", "open gripper", "close arm"]


def test_capture_error_releases_devices() -> None:
    events = []
    with pytest.raises(RuntimeError, match="capture failed"):
        with open_devices(FakeDriver("camera", events)):
            raise RuntimeError("capture failed")
    assert events == ["open camera", "close camera"]
