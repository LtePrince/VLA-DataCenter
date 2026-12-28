"""单臂人工模式切换。普通任务不能调用此流程。"""

import math
import time
from typing import Literal

from pydantic import BaseModel, ConfigDict, Field, field_validator

from vla_datacenter.configs import get_arms
from vla_datacenter.drivers.arm.base import ArmNotReady
from vla_datacenter.drivers.arm.nero.diagnostics import ModeReport, NeroMITProbe
from vla_datacenter.drivers.arm.nero.mode import send_mode
from vla_datacenter.utils.control_lock import control_session

from .endpoint import ArmEndpoint
from .hold import stationary_sample
from .readiness import mode_issue

Source = Literal["CAN_CTRL", "ETHERNET_CONTROL_MODE"]
Motion = Literal["MOVE_J", "MOVE_MIT"]


class ModeChange(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True, frozen=True)
    expected_control_mode: Source
    expected_mode_feedback: Motion
    control_mode: Source
    mode_feedback: Motion
    speed_percent: int = Field(ge=1, le=100)
    confirmed: bool

    @field_validator("confirmed")
    @classmethod
    def require_confirmation(cls, value: bool) -> bool:
        if not value:
            raise ValueError("切换前需要操作员确认机械臂已可靠支撑")
        return value


def change_mode(endpoint: ArmEndpoint, command: ModeChange) -> None:
    expected = command.expected_control_mode, command.expected_mode_feedback
    target = command.control_mode, command.mode_feedback
    if expected == target:
        raise ArmNotReady("控制来源与运动模式均未改变")
    config = endpoint.config
    with control_session(config.channel) as (lease,):

        def check():
            lease.verify()
            current = endpoint.read_joints()
            if current.side != endpoint.side or current.channel != config.channel:
                raise ArmNotReady("反馈通道与所选机械臂不符")
            if (current.control_mode, current.mode_feedback) != expected:
                raise ArmNotReady("当前模式已变化，请重新核对")
            if issue := mode_issue(current):
                raise ArmNotReady(issue)
            return current

        first = check()

        def verify_before_send():
            # 固件查询可能阻塞。查询完成后重新观察连续的静止反馈。
            last = first.timestamp
            deadline = time.monotonic() + 0.2
            while True:
                current = check()
                if current.timestamp <= last or any(
                    abs(a.position_rad - b.position_rad) > math.radians(0.5)
                    for a, b in zip(current.joints, first.joints, strict=True)
                ):
                    raise ArmNotReady("切换前关节移动或反馈未更新")
                last = current.timestamp
                if time.monotonic() >= deadline:
                    break
                time.sleep(0.02)
            lease.verify()
            if time.time() - last > 0.15:
                raise ArmNotReady("切换前反馈已过期")

        send_mode(
            config,
            control_mode=command.control_mode,
            mode_feedback=command.mode_feedback,
            speed_percent=command.speed_percent,
            verify=verify_before_send,
        )
        lease.verify()


def probe_left_mit() -> ModeReport:
    """按左臂配置单独检查模式切换，断开连接后再释放锁。"""
    config = get_arms()["left"]
    with control_session(config.channel) as (lease,):
        arm = NeroMITProbe(config.channel, firmware=config.sdk_profile)
        try:
            arm.open(lease=lease, manual_mode=False)
            return arm.run(config.firmware_version, lease.verify, stationary_sample)
        finally:
            arm.close()
