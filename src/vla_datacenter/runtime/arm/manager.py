"""管理左右臂和人工操作互斥，按需创建独立驱动连接。"""

from vla_datacenter.configs import Side
from vla_datacenter.drivers.arm import Arm, ArmNotReady, ArmSample
from vla_datacenter.drivers.arm.feedback import FeedbackUnavailable
from vla_datacenter.runtime.resources import Conflict, ResourceManager

from . import readiness
from .endpoint import ArmEndpoint
from .feedback import JointSnapshot
from .initialization import ArmInitialization, initialize_arm
from .mode import ModeChange, change_mode
from .parameters import ParameterSnapshot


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
        endpoint = self._arms[side]
        with self.resources.manual_arm():
            return endpoint.check_control()

    def hold_current(self, side: Side, duration_s: float) -> tuple[float, ...]:
        endpoint = self._arms[side]
        with self.resources.manual_arm():
            return endpoint.hold_current(duration_s)

    def switch_mode(self, side: Side, command: ModeChange) -> None:
        with self.resources.manual_arm():
            change_mode(self._arms[side], command)

    def initialize_arm(self, side: Side, command: ArmInitialization) -> ArmSample:
        """只在人工确认后初始化所选臂，连接关闭后再释放锁。"""
        if command.confirmed is not True or command.enable_hold_confirmed is not True:
            raise ArmNotReady("初始化需要人工确认使能和原位保持")
        endpoint = self._arms[side]
        with self.resources.manual_arm():
            return initialize_arm(endpoint)

    def require_ready(
        self,
        *,
        align: bool = False,
        stationary: bool = False,
        standalone_home: bool = False,
    ) -> None:
        """启动动作前重新采样双臂，复核控制锁和反馈时效。"""
        snapshots = {}
        labels = readiness.ARM_LABELS
        for side, config in self.configs.items():
            try:
                sample = self.read_joints(side)
            except FeedbackUnavailable as exc:
                raise Conflict(f"{labels[side]}反馈不可用，{exc}") from exc
            if sample.side != side or sample.channel != config.channel:
                raise Conflict(f"{labels[side]}反馈通道不匹配")
            snapshots[side] = sample
        self.resources.check_locks()
        readiness.require_ready(
            snapshots,
            align=align,
            stationary=stationary,
            standalone_home=standalone_home,
        )
