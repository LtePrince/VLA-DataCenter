"""管理左右臂配置、反馈和人工操作，按需创建独立的驱动连接。"""

import logging
from dataclasses import dataclass

from pydantic import BaseModel, ConfigDict, field_validator

from vla_datacenter.configs import ArmConfig, SDKProfile, Side, get_arms
from vla_datacenter.drivers.arm import Arm, ArmBusy, ArmNotReady, ArmSample, create_arm
from vla_datacenter.drivers.arm.control import control_session
from vla_datacenter.drivers.arm.feedback import FeedbackUnavailable
from vla_datacenter.drivers.arm.mit_probe import ModeReport, NeroMITProbe
from vla_datacenter.runtime.arm_mode import ModeChange, change_mode
from vla_datacenter.runtime.devices import open_devices
from vla_datacenter.runtime.joints import (
    ALIGNMENT_HINT,
    JointSnapshot,
    aligned,
    read_joints,
)
from vla_datacenter.runtime.parameters import ParameterSnapshot, query_parameters
from vla_datacenter.runtime.readiness import startup_issue
from vla_datacenter.runtime.resources import Conflict, ResourceManager


class ArmInitialization(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True, frozen=True)
    confirmed: bool
    enable_hold_confirmed: bool

    @field_validator("confirmed", "enable_hold_confirmed")
    @classmethod
    def require_confirmation(cls, value: bool) -> bool:
        if not value:
            raise ValueError("请确认原任务已终止、现场已支撑并允许使能和原位保持")
        return value


@dataclass(frozen=True, slots=True)
class ArmEndpoint:
    """一只机械臂的配置和访问入口，不缓存活动连接。"""

    side: Side
    config: ArmConfig

    def create_driver(self) -> Arm:
        return create_arm(self.config.channel, firmware=self.config.sdk_profile)

    def read_joints(self) -> JointSnapshot:
        return read_joints(self.side, config=self.config)

    def query_parameters(self) -> ParameterSnapshot:
        return query_parameters(self.side, config=self.config)


class ArmManager:
    def __init__(self, resources: ResourceManager):
        self.resources = resources
        self.configs = resources.configs
        self._arms = {
            side: ArmEndpoint(side, config) for side, config in self.configs.items()
        }

    @property
    def left(self) -> ArmEndpoint:
        return self._arms["left"]

    @property
    def right(self) -> ArmEndpoint:
        return self._arms["right"]

    def create_driver(self, side: Side) -> Arm:
        return self._arms[side].create_driver()

    def read_joints(self, side: Side) -> JointSnapshot:
        return self._arms[side].read_joints()

    def query_parameters(self, side: Side) -> ParameterSnapshot:
        return self._arms[side].query_parameters()

    def check_control(self, side: Side) -> tuple[float, ...]:
        config = self._arms[side].config
        with self.resources.manual_arm():
            return check_control(config.channel, config.sdk_profile)

    def hold_current(self, side: Side, duration_s: float) -> tuple[float, ...]:
        config = self._arms[side].config
        with self.resources.manual_arm():
            return hold_current(config.channel, config.sdk_profile, duration_s)

    def switch_mode(self, side: Side, command: ModeChange) -> None:
        with self.resources.manual_arm():
            change_mode(self._arms[side], command)

    def initialize_arm(self, side: Side, command: ArmInitialization) -> ArmSample:
        """只在人工确认后初始化所选臂，连接关闭后再释放锁。"""
        if command.confirmed is not True or command.enable_hold_confirmed is not True:
            raise ArmNotReady("初始化需要人工确认使能和原位保持")
        endpoint = self._arms[side]
        config = endpoint.config
        with self.resources.manual_arm(), control_session(config.channel) as (lease,):
            arm = endpoint.create_driver()
            try:
                arm.open(lease=lease, manual_mode=False)
                sample = arm.initialize(config.firmware_version, side=side)
                lease.verify()
                return sample
            except (ArmNotReady, ArmBusy):
                raise
            except Exception as exc:
                logging.getLogger(__name__).exception(
                    "%s 机械臂初始化中断", config.channel
                )
                raise RuntimeError("机械臂初始化通信异常") from exc
            finally:
                arm.close()

    def require_ready(
        self,
        *,
        align: bool = False,
        stationary: bool = False,
        standalone_home: bool = False,
    ) -> None:
        """启动动作前重新采样双臂，复核控制锁和反馈时效。"""
        snapshots = {}
        labels = {"left": "左臂", "right": "右臂"}
        for side, config in self.configs.items():
            try:
                sample = self.read_joints(side)
            except FeedbackUnavailable as exc:
                raise Conflict(f"{labels[side]}反馈不可用，{exc}") from exc
            if sample.side != side or sample.channel != config.channel:
                raise Conflict(f"{labels[side]}反馈通道不匹配")
            snapshots[side] = sample
        self.resources.check_locks()
        # 等两臂都返回后再判定时效，以免等待另一臂期间首个快照已过期。
        for side, sample in snapshots.items():
            if issue := startup_issue(sample, standalone_home=standalone_home):
                raise Conflict(f"{labels[side]}{issue}")
            if stationary and not sample.stationary:
                raise Conflict(f"请等待{labels[side]}静止且速度反馈正常再回 HOME")
        if align and not aligned(
            tuple(j.position_rad for j in snapshots["left"].joints),
            tuple(j.position_rad for j in snapshots["right"].joints),
        ):
            raise Conflict(ALIGNMENT_HINT)


def check_control(channel: str, firmware: SDKProfile) -> tuple[float, ...]:
    arm = create_arm(channel, firmware=firmware)
    with open_devices(arm):
        return arm.check_control()


def hold_current(
    channel: str, firmware: SDKProfile, duration_s: float
) -> tuple[float, ...]:
    arm = create_arm(channel, firmware=firmware)
    with open_devices(arm):
        return arm.hold_current(duration_s)


def probe_left_mit() -> ModeReport:
    """按左臂配置单独检查模式切换，断开连接后再释放锁。"""
    config = get_arms()["left"]
    with control_session(config.channel) as (lease,):
        arm = NeroMITProbe(config.channel, firmware=config.sdk_profile)
        try:
            arm.open(lease=lease, manual_mode=False)
            return arm.run(config.firmware_version, lease.verify)
        finally:
            arm.close()
