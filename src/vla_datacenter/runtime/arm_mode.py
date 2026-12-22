"""人工切换单臂控制来源和运动模式。普通任务不能调用此流程。"""

import math
import time
from typing import Literal

from pydantic import BaseModel, ConfigDict, Field, field_validator

from vla_datacenter.configs import Side, get_arms
from vla_datacenter.drivers.arm.base import ArmNotReady
from vla_datacenter.drivers.arm.control import check_old_controllers, control_lock
from vla_datacenter.drivers.arm.mode import send_mode
from vla_datacenter.runtime.joints import JointSnapshot, read_joints
from vla_datacenter.runtime.readiness import device_issue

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


def mode_issue(snapshot: JointSnapshot) -> str | None:
    issue = device_issue(snapshot)
    if issue:
        return issue
    if snapshot.control_mode not in ("CAN_CTRL", "ETHERNET_CONTROL_MODE"):
        return "当前控制来源不支持切换"
    if snapshot.mode_feedback == "MOVE_J":
        if snapshot.motion_status != "REACH_TARGET_POS_SUCCESSFULLY":
            return "请等待 MOVE_J 运动结束"
    elif snapshot.mode_feedback != "MOVE_MIT":
        return "当前运动模式不支持切换"
    if any(
        j.velocity_rad_s is None or not abs(j.velocity_rad_s) <= 0.02
        for j in snapshot.joints
    ):
        return "请确认七轴静止且速度反馈正常"
    return None


def change_mode(side: Side, command: ModeChange) -> None:
    expected = command.expected_control_mode, command.expected_mode_feedback
    target = command.control_mode, command.mode_feedback
    if expected == target:
        raise ArmNotReady("控制来源与运动模式均未改变")
    config = get_arms()[side]
    check_old_controllers()
    with control_lock(config.channel) as lease:

        def check():
            lease.verify()
            current = read_joints(side)
            if current.side != side or current.channel != config.channel:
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
            check_old_controllers()
            lease.verify()
            if time.time() - last > 0.15:
                raise ArmNotReady("切换前反馈已过期")

        check_old_controllers()
        send_mode(
            config,
            control_mode=command.control_mode,
            mode_feedback=command.mode_feedback,
            speed_percent=command.speed_percent,
            verify=verify_before_send,
        )
        lease.verify()
