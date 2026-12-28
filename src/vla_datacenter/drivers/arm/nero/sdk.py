"""隔离 pyAgxArm 的连接、缓存及私有发送接口。"""

from collections.abc import Callable
from typing import TYPE_CHECKING, NamedTuple

from vla_datacenter.configs import sdk_profile_for
from vla_datacenter.types.nero import JOINT_GROUPS, MotorPower

from ..base import ArmNotReady

if TYPE_CHECKING:
    from vla_datacenter.drivers.gripper import AgxGripper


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


class SDKFeedback(NamedTuple):
    status_time: float
    angle_times: tuple[float, ...]
    angles: tuple[float, ...]
    driver_times: tuple[float, ...]
    flags: tuple[int, ...]
    mode: str
    source: int
    motion: int
    arm_status: int
    teach: int
    error: int


class NeroSDKAdapter:
    """一条控制连接只创建一个 SDK 实例。控制锁的生命周期由 NeroArm 管理。"""

    def __init__(self, channel: str, firmware: str):
        self.channel = channel
        self.firmware = firmware
        self._robot = None

    def open(self, *, manual_mode: bool) -> None:
        robot = _create_robot(self.channel, self.firmware)
        try:
            robot.connect()
            comm = robot._ctx.get_comm()
            comm.send_bus = _GuardedSender(
                getattr(comm, "send_bus", None), manual_mode=manual_mode
            )
            self._robot = robot
            if manual_mode:
                self.disable_auto_mode()
        except BaseException:
            self._robot = None
            robot.disconnect()
            raise

    def close(self) -> None:
        robot, self._robot = self._robot, None
        if robot is not None:
            robot.disconnect()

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

    def prepare_initialization(self, verify: Callable[[], None]) -> None:
        sender = self._connected()._ctx.get_comm().send_bus
        if sender._manual_mode:
            raise ArmNotReady("初始化需要独立持锁的人工控制会话")
        sender.verify = verify
        self.disable_auto_mode()

    def disable_auto_mode(self) -> None:
        self._connected().set_auto_set_motion_mode_enabled(False)
        if self.auto_mode_enabled():
            raise ArmNotReady(f"{self.channel} SDK 自动模式切换未关闭")

    def auto_mode_enabled(self) -> bool:
        return self._connected().get_auto_set_motion_mode_enabled() is not False

    def request_feedback(self) -> bool:
        # 1.11 冷启动只在所有反馈均缺失时请求恢复推流。
        robot = self._connected()
        if (
            robot.get_arm_status() is None
            and all(getattr(robot._parser, name, None) is None for name in JOINT_GROUPS)
            and all(robot.get_driver_states(i) is None for i in range(1, 8))
        ):
            robot.set_normal_mode()
            self._connected()
            return True
        return False

    def motor_velocities(self) -> tuple[tuple[float, float] | None, ...]:
        parser = self._connected()._parser
        motors = (getattr(parser, f"motor_state_{i}", None) for i in range(1, 8))
        return tuple(
            None if motor is None else (motor.timestamp, motor.msg.velocity)
            for motor in motors
        )

    def feedback(self) -> SDKFeedback | None:
        """同时取回控制器、四组角度与七轴低速帧，不能用聚合角度判断缺帧。"""
        robot = self._connected()
        status = robot.get_arm_status()
        parts = [getattr(robot._parser, name, None) for name in JOINT_GROUPS]
        states = [robot.get_driver_states(j) for j in range(1, 8)]
        if status is None or any(m is None for m in (*parts, *states)):
            return None
        ts = status.timestamp
        msg = status.msg
        mode, source, motion = msg.mode_feedback, msg.ctrl_mode, msg.motion_status
        arm_status, teach, error = msg.arm_status, msg.teach_status, msg.err_code
        if status.timestamp != ts:
            raise ArmNotReady(f"{self.channel} 状态帧在读取期间变化")
        angle_times = tuple(m.timestamp for m in parts)
        feedback = robot.get_joint_angles()
        if feedback is None:
            return None
        try:
            mode_name = robot.ARM_STATUS.ModeFeedback(mode).name
        except ValueError as exc:
            raise ArmNotReady(f"{self.channel} 运动模式未知") from exc
        # SDK 解析线程会原地更新对象。只交出这一轮复制出的值。
        return SDKFeedback(
            status_time=ts,
            angle_times=angle_times,
            angles=tuple(feedback.msg),
            driver_times=tuple(s.timestamp for s in states),
            flags=tuple(s.msg.foc_status_code for s in states),
            mode=mode_name,
            source=int(source),
            motion=int(motion),
            arm_status=int(arm_status),
            teach=int(teach),
            error=int(error),
        )

    def joint_limits(self):
        return self._connected().get_config()["joint_limits"]

    def set_power(self, power: MotorPower) -> None:
        """SDK 高层 enable/disable 可能附带推流或模式命令，仅发全轴 0x471。"""
        robot = self._connected()
        try:
            robot._send_msg(
                robot._MSG_MotorEnableDisableConfig(
                    joint_index=8, enable_flag=power.value
                )
            )
        except Exception as exc:
            raise ArmNotReady(f"{self.channel} 七轴使能或失能指令发送失败") from exc
        # 底层 CAN 某些发送异常可能被 SDK 捕获，发送后还要检查本连接。
        self._connected()

    def clear_error(self) -> None:
        self._connected().clear_joint_error()
        self._connected()

    def select_mit(self) -> None:
        self._connected().set_motion_mode("mit")
        self._connected()

    def move_mit(self, target, *, check, kp, kd, torque) -> None:
        for j, (angle, effort) in enumerate(zip(target, torque, strict=True), 1):
            check()
            self._connected().move_mit(
                joint_index=j, p_des=angle, v_des=0.0, kp=kp, kd=kd, t_ff=effort
            )
        self._connected()

    def wrap_sender(self, wrapper: Callable):
        """诊断连接的额外发送检查位于公共发送保护之内。"""
        sender = self._connected()._ctx.get_comm().send_bus
        sender._bus = wrapper(sender._bus)
        return sender._bus

    def observe_frames(self, observe: Callable) -> None:
        self._connected()._ctx.register_parser_packet_fun(observe)

    def check_connection(self) -> None:
        self._connected()
