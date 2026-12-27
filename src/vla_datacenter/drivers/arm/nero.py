"""NERO 七轴机械臂。连接和单臂初始化均需显式调用。"""

import math
import time
from collections.abc import Callable
from contextlib import ExitStack
from dataclasses import dataclass
from typing import TYPE_CHECKING, get_args

from vla_datacenter.configs import SDKProfile, Side, sdk_profile_for

from .base import ArmNotReady, ArmSample
from .control import ControlLease, control_session

if TYPE_CHECKING:
    from vla_datacenter.drivers.gripper import AgxGripper

FIRMWARE = get_args(SDKProfile)
# NERO 现场角度限位。J6 正向上限为 50°。
LIMITS_DEG = (
    (-155, 155),
    (-100, 100),
    (-158, 158),
    (-58, 123),
    (-158, 158),
    (-42, 50),
    (-90, 90),
)
MARGIN_DEG = 2
_PERIOD = 1 / 50
_MAX_AGE = 0.15
_GROUPS = ("joint_12", "joint_34", "joint_56", "joint_7")


def _create_robot(channel: str, firmware: str):
    try:
        import pyAgxArm as sdk
    except ImportError as exc:
        raise RuntimeError("缺少 pyAgxArm，请安装 requirements-arm.txt") from exc

    profile = getattr(sdk.NeroFW, firmware.upper(), None)
    if profile is None:
        raise ArmNotReady(f"pyAgxArm 缺少 {firmware}，请按 requirements-arm.txt 安装")
    config = sdk.create_agx_arm_config(
        robot=sdk.ArmModel.NERO,
        firmeware_version=profile,
        interface="socketcan",
        channel=channel,
    )
    robot = sdk.AgxArmFactory.create_arm(config)
    robot.set_joint_limits_enabled(True)
    return robot


class _GuardedSender:
    """按连接记住首个发送失败，防止 SDK 收到新反馈后清掉 last_error。"""

    def __init__(self, bus, *, manual_mode: bool):
        if not callable(getattr(bus, "send", None)):
            raise ArmNotReady("SDK 缺少 CAN 发送接口，无法监测丢帧")
        self._bus = bus
        self._manual_mode = manual_mode
        self.verify: Callable[[], None] | None = None
        self.failed = False

    def send(self, msg, timeout=None):
        if self.failed:
            raise ArmNotReady("检测到 CAN 发送丢帧，已停止发送")
        try:
            if self._manual_mode and msg.arbitration_id == 0x151:
                raise ArmNotReady("当前连接禁止发送模式切换指令")
            if self.verify is not None:
                self.verify()
            self._bus.send(msg, timeout)
        except Exception:
            # 官方 SDK 可能吞掉 ENOBUFS / ENETDOWN，后续帧也必须停止。
            self.failed = True
            raise

    def shutdown(self):
        self._bus.shutdown()


def _joint_limits(limits, joint: int) -> tuple[float, float]:
    """反馈和目标都使用 SDK 限位与现场限位的交集，单位为弧度。"""
    lo, hi = limits[f"joint{joint}"]
    lower, upper = LIMITS_DEG[joint - 1]
    return max(lo, math.radians(lower)), min(hi, math.radians(upper))


def _drift(a: ArmSample, b: ArmSample) -> float:
    return max(abs(x - y) for x, y in zip(a.angles, b.angles, strict=True))


@dataclass(frozen=True)
class _State:
    sample: ArmSample
    source: int
    motion: int
    enabled: tuple[bool, ...]


class NeroArm:
    def __init__(self, channel: str, *, firmware: str):
        if firmware not in FIRMWARE:
            raise ValueError(f"不支持的 NERO 驱动配置 {firmware}")
        self.channel = channel
        self.firmware = firmware
        self._robot = None
        self._lease: ControlLease | None = None
        self._resources = ExitStack()

    def open(
        self, *, lease: ControlLease | None = None, manual_mode: bool = True
    ) -> None:
        if self._robot is not None:
            raise RuntimeError("机械臂已连接")
        with ExitStack() as stack:
            if lease is None:
                (lease,) = stack.enter_context(control_session(self.channel))
            else:
                if lease.channel != self.channel:
                    raise ArmNotReady("控制权与当前机械臂通道不符")
                lease.verify()
            robot = _create_robot(self.channel, self.firmware)
            stack.callback(robot.disconnect)
            robot.connect()
            comm = robot._ctx.get_comm()
            comm.send_bus = _GuardedSender(
                getattr(comm, "send_bus", None), manual_mode=manual_mode
            )
            if manual_mode:
                robot.set_auto_set_motion_mode_enabled(False)
                if robot.get_auto_set_motion_mode_enabled() is not False:
                    raise ArmNotReady(f"{self.channel} SDK 自动模式切换未关闭")
            self._resources = stack.pop_all()
            self._lease = lease
            self._robot = robot

    def close(self) -> None:
        self._robot = None
        self._lease = None
        self._resources.close()

    def _connected(self):
        robot = self._robot
        if robot is None or not robot.is_connected():
            raise ArmNotReady("机械臂未连接或 CAN 通信异常")
        sender = getattr(robot._ctx.get_comm(), "send_bus", None)
        if not isinstance(sender, _GuardedSender):
            raise ArmNotReady("CAN 发送丢帧监测失效")
        if sender.failed:
            raise ArmNotReady("检测到 CAN 发送丢帧")
        if robot.has_comm_error():
            raise ArmNotReady("CAN 通信异常")
        return robot

    def initialize(
        self, expected_version: str, *, side: Side | None = None
    ) -> ArmSample:
        from .bringup import initialize

        robot = self._connected()
        sender = robot._ctx.get_comm().send_bus
        if self._lease is None or sender._manual_mode:
            raise ArmNotReady("初始化需要独立持锁的人工控制会话")
        sender.verify = self._lease.verify
        return initialize(self, robot, self._lease, expected_version, side=side)

    def _read_state(self) -> _State | None:
        """共享的反馈校验。控制来源、到位与使能要求由具体阶段决定。"""
        robot = self._connected()
        status = robot.get_arm_status()
        # 此 SDK 的聚合读数会用 0 填充还未收到的组，时间戳也只取最后一组。
        parts = [getattr(robot._parser, k, None) for k in _GROUPS]
        states = [robot.get_driver_states(j) for j in range(1, 8)]
        if status is None or any(m is None for m in (*parts, *states)):
            return None
        ts = status.timestamp
        # 解析线程原地刷新 SDK 缓存，先复制同一帧的所有控制字段。
        msg = status.msg
        mode, source, motion = msg.mode_feedback, msg.ctrl_mode, msg.motion_status
        arm_status, teach, error = msg.arm_status, msg.teach_status, msg.err_code
        if status.timestamp != ts:
            raise ArmNotReady(f"{self.channel} 状态帧在读取期间变化")
        angle_times = tuple(m.timestamp for m in parts)
        feedback = robot.get_joint_angles()
        if feedback is None:
            return None
        q = tuple(feedback.msg)  # SDK 缓存会在下一次读取时原地更新
        now = time.time()
        timestamps = (ts, *angle_times, *(s.timestamp for s in states))
        for stamp in timestamps:
            if not 0 <= now - stamp <= _MAX_AGE:
                raise ArmNotReady(f"{self.channel} CAN 反馈时间戳异常或已过期")
        enums = robot.ARM_STATUS
        if arm_status != enums.ArmStatus.NORMAL or error != 0:
            raise ArmNotReady(
                f"{self.channel} 控制器异常（{arm_status}，错误码 {error}）"
            )
        if teach != enums.TeachingState.DISABLED:
            raise ArmNotReady(f"{self.channel} 未退出示教模式")
        if motion not in (
            enums.MotionStatus.REACH_TARGET_POS_SUCCESSFULLY,
            enums.MotionStatus.REACH_TARGET_POS_FAILED,
        ):
            raise ArmNotReady(f"{self.channel} 执行状态未知")
        if mode == enums.ModeFeedback.UNKNOWN:
            raise ArmNotReady(f"{self.channel} 运动模式未知")
        if len(q) != 7:
            raise ArmNotReady("未收到完整七轴角度")
        limits = robot.get_config()["joint_limits"]
        enabled = []
        for j, (angle, state) in enumerate(zip(q, states, strict=True), 1):
            # 低速状态的 bit 6 为使能位，其余位均为异常标记。
            flags = state.msg.foc_status_code
            if flags not in (0, 0x40):
                raise ArmNotReady(f"关节 {j} 驱动器报告故障")
            enabled.append(flags == 0x40)
            lo, hi = _joint_limits(limits, j)
            if not math.isfinite(angle) or not lo <= angle <= hi:
                raise ArmNotReady(f"关节 {j} 角度无效或越界")
        sample = ArmSample(
            q, ts, angle_times, min(timestamps), enums.ModeFeedback(mode).name
        )
        return _State(sample, source, motion, tuple(enabled))

    def poll(self, *, allow_unreached_j: bool = False) -> ArmSample | None:
        state = self._read_state()
        if state is None:
            return None
        enums = self._robot.ARM_STATUS
        if state.source != enums.CtrlMode.CAN_CTRL:
            raise ArmNotReady(f"{self.channel} 未切换至 CAN 控制")
        if (
            not state.sample.mit
            and not (allow_unreached_j and state.sample.mode_feedback == "MOVE_J")
            and state.motion != enums.MotionStatus.REACH_TARGET_POS_SUCCESSFULLY
        ):
            raise ArmNotReady("控制器上一个运动目标尚未到位")
        if not all(state.enabled):
            raise ArmNotReady(f"关节 {state.enabled.index(False) + 1} 未使能")
        return state.sample

    def _stationary_sample(self) -> ArmSample:
        deadline = time.monotonic() + 2.0
        first = None
        while time.monotonic() < deadline:
            current = self.poll()
            if current is None:
                if first is not None:
                    raise ArmNotReady("关节反馈中断")
            elif first is None:
                first = current
                started = time.monotonic()
            elif _drift(current, first) > math.radians(0.5):
                raise ArmNotReady("接管前检测到关节移动")
            elif time.monotonic() - started >= 0.2 and all(
                new > old for new, old in zip(current.angle_times, first.angle_times)
            ):
                return current
            time.sleep(_PERIOD)
        raise ArmNotReady("等待完整、持续的七轴反馈超时")

    def verify_firmware(self) -> str:
        """检查当前连接的固件是否适用所选驱动，返回设备报告的版本号。"""
        info = self._connected().get_firmware(timeout=1.0, min_interval=0.0)
        if info is None:
            raise ArmNotReady(f"{self.channel} 未收到固件版本应答")
        if not isinstance(info, dict) or "software_version" not in info:
            raise ArmNotReady(f"{self.channel} 固件应答缺少 software_version")
        version = info["software_version"]
        try:
            profile = sdk_profile_for(version)
        except ValueError as exc:
            raise ArmNotReady(f"{self.channel} {exc}") from exc
        if profile != self.firmware:
            raise ArmNotReady(
                f"{self.channel} 实测固件 {version} 需要 {profile}，"
                f"当前配置为 {self.firmware}，请核对机械臂配置"
            )
        return version

    def create_master_gripper(self, check: Callable[[], None]) -> "AgxGripper":
        """主夹爪借用当前手臂的 SDK 连接。"""
        from vla_datacenter.drivers.gripper import AgxGripper

        check()
        return AgxGripper(self._connected(), check)

    def sample(self, *, allow_unreached_j: bool = False) -> ArmSample:
        sample = self.poll(allow_unreached_j=allow_unreached_j)
        if sample is None:
            raise ArmNotReady(f"{self.channel} 七轴反馈中断")
        return sample

    def validate_target(self, target: tuple[float, ...], margin: float = 0.0) -> None:
        limits = self._connected().get_config()["joint_limits"]
        if len(target) != 7:
            raise ArmNotReady("需要七个关节目标")
        for j, angle in enumerate(target, 1):
            lo, hi = _joint_limits(limits, j)
            if (
                not math.isfinite(angle)
                or not lo + margin - 1e-12 <= angle <= hi - margin + 1e-12
            ):
                raise ArmNotReady(f"{self.channel} 关节 {j} 目标超出工作限位")

    def command(
        self,
        target: tuple[float, ...],
        *,
        check: Callable[[], None],
        kp: float = 10.0,
        kd: float = 0.8,
        torque: tuple[float, ...] = (0.0,) * 7,
    ) -> None:
        self.validate_target(target)
        if not 0 < kp <= 10 or not 0 < kd <= 0.8:
            raise ArmNotReady("MIT 刚度或阻尼异常")
        if len(torque) != 7 or any(not -16 <= t <= 16 for t in torque):
            raise ArmNotReady("重力补偿力矩无效")
        for j, (angle, effort) in enumerate(zip(target, torque, strict=True), 1):
            check()
            self._connected().move_mit(
                joint_index=j, p_des=angle, v_des=0.0, kp=kp, kd=kd, t_ff=effort
            )
        self._connected()

    def check_control(self) -> tuple[float, ...]:
        """已持锁时仅检查已有的 CAN 控制状态与反馈，不发运动指令。"""
        return self._stationary_sample().angles

    def hold_current(self, duration_s: float = 1.0) -> tuple[float, ...]:
        """冻结一次静止姿态，在给定时间内以 50 Hz 重发七轴 MIT 目标。"""
        if not math.isfinite(duration_s) or duration_s < 0.2:
            raise ValueError("保持时间至少 0.2 秒，以便验证 MOVE_MIT 反馈")
        robot = self._connected()
        lease = self._lease
        if lease is None:
            raise ArmNotReady("机械臂未取得控制锁")
        lease.verify()
        self.verify_firmware()
        target = self._stationary_sample()
        if not target.mit or robot.get_auto_set_motion_mode_enabled() is not False:
            raise ArmNotReady("保持原位需要先人工切换至 CAN 和 MOVE_MIT")
        start = time.monotonic()
        end = start + duration_s
        confirmed = False
        first_cycle_sent = None
        while True:
            sample = self.poll()
            if sample is None or _drift(sample, target) > math.radians(5):
                raise ArmNotReady("关节反馈中断或偏离初始姿态超过 5 度")
            now = time.monotonic()
            if not sample.mit:
                raise ArmNotReady("控制器已退出 MOVE_MIT")
            if first_cycle_sent is not None and sample.status_time > first_cycle_sent:
                confirmed = True
            if (now - start >= 0.15 or now >= end) and not confirmed:
                raise ArmNotReady("未收到新的 MOVE_MIT 状态反馈")
            if now >= end:
                return target.angles
            self.command(target.angles, check=lease.verify)
            if first_cycle_sent is None:
                first_cycle_sent = time.time()
            time.sleep(max(0, min(end, now + _PERIOD) - time.monotonic()))
