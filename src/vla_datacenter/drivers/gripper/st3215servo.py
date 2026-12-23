"""ST3215 磁编码舵机驱动。"""

import struct

from vla_datacenter.types.st3215 import EEPROMLock, Register, ServoMode, TorqueSwitch
from vla_datacenter.utils.communication import SerialConfig, SerialLink
from vla_datacenter.utils.protocol import ST3215Protocol

from .base import ServoState


class ST3215Servo:
    """ST3215 舵机驱动。上层负责保存和刷新舵机状态。"""

    _START = Register.SERVO_MAJOR
    _SIZE = Register.PRESENT_CURRENT + 2 - _START

    def __init__(
        self,
        port: str,
        servo_id: int,
    ):
        """初始化舵机驱动。

        port: 串口设备路径。
        servo_id: 舵机通信 ID。
        """
        self._id = servo_id

        self._link = SerialLink(SerialConfig(port=port))

        self._protocol = ST3215Protocol(self._link)

    def open(self) -> None:
        """打开串口连接。"""
        self._link.open()

    def close(self) -> None:
        """关闭串口连接。"""
        self._link.close()

    def ping(self) -> None:
        """检查舵机通信是否正常。"""
        self._protocol.ping(self._id)

    @staticmethod
    def _decode_signed(raw: int) -> int:
        """解析最高位为方向位的双字节数据。

        raw: 原始 16 位寄存器数值。
        返回值: 带正负方向的整数。
        """
        magnitude = raw & 0x7FFF

        return -magnitude if raw & 0x8000 else magnitude

    @classmethod
    def _decode_state(cls, data: bytes) -> ServoState:
        """将连续寄存器数据解析为舵机状态。

        data: 从 _START 开始读取的连续寄存器数据。
        返回值: 当前舵机状态快照。
        """

        def byte(reg: Register) -> int:
            return data[reg - cls._START]

        def word(reg: Register) -> int:
            return struct.unpack_from("<H", data, reg - cls._START)[0]

        def signed_word(reg: Register) -> int:
            return cls._decode_signed(word(reg))

        load = word(Register.PRESENT_LOAD)
        torque_switch = byte(Register.TORQUE_ENABLE)

        if torque_switch not in (TorqueSwitch.DISABLE, TorqueSwitch.ENABLE):
            raise RuntimeError(f"当前状态模型不支持扭矩开关值 {torque_switch}")

        return ServoState(
            # 设备信息
            model=word(Register.SERVO_MAJOR),
            servo_id=byte(Register.ID),
            mode=byte(Register.MODE),
            # 位置反馈
            position=signed_word(Register.PRESENT_POSITION),
            goal=signed_word(Register.GOAL_POSITION),
            feedback_goal=word(Register.FEEDBACK_GOAL),
            # 运动参数
            acceleration=byte(Register.ACCELERATION),
            goal_pwm=word(Register.GOAL_PWM),
            goal_speed=word(Register.GOAL_SPEED),
            speed=signed_word(Register.PRESENT_SPEED),
            moving=bool(byte(Register.MOVING)),
            # 扭矩与负载
            enabled=torque_switch == TorqueSwitch.ENABLE,
            torque=word(Register.TORQUE_LIMIT),
            max_torque=word(Register.MAX_TORQUE),
            load=load & 0x03FF,
            load_reverse=bool(load & 0x0400),
            # 传感器反馈
            voltage=byte(Register.PRESENT_VOLTAGE) / 10,
            temperature=byte(Register.PRESENT_TEMPERATURE),
            current=signed_word(Register.PRESENT_CURRENT),
            # 位置配置
            offset=word(Register.POSITION_OFFSET),
            low=word(Register.MIN_POSITION),
            high=word(Register.MAX_POSITION),
            # 设备状态
            pending=bool(byte(Register.ASYNC_WRITE)),
            fault=byte(Register.STATUS),
        )

    def read(self) -> ServoState:
        """读取并返回一次舵机状态快照。"""

        data = self._protocol.read_registers(self._id, self._START, self._SIZE)
        return self._decode_state(data)

    def enable(self) -> None:
        """使能舵机扭矩输出。"""

        self._protocol.write_registers(
            self._id,
            Register.TORQUE_ENABLE,
            bytes((TorqueSwitch.ENABLE,)),
        )

    def disable(self) -> None:
        """关闭舵机扭矩输出。"""

        self._protocol.write_registers(
            self._id,
            Register.TORQUE_ENABLE,
            bytes((TorqueSwitch.DISABLE,)),
        )

    def unlock_eeprom(self) -> None:
        """允许 EEPROM 配置掉电保存。"""

        self._protocol.write_registers(
            self._id,
            Register.EEPROM_LOCK,
            bytes((EEPROMLock.UNLOCK,)),
        )

    def lock_eeprom(self) -> None:
        """禁止 EEPROM 配置掉电保存。"""

        self._protocol.write_registers(
            self._id,
            Register.EEPROM_LOCK,
            bytes((EEPROMLock.LOCK,)),
        )

    def set_mode(self, mode: ServoMode) -> None:
        """设置舵机运行模式。

        mode: 目标运行模式，取值见 ServoMode。
        """

        self._protocol.write_registers(
            self._id,
            Register.MODE,
            bytes((mode,)),
        )

    def set_torque_limit(self, limit: int) -> None:
        """设置运行限矩。

        limit: 扭矩限制原值，范围 0～1000，单位为 0.1%。
        """

        if not 0 <= limit <= 1000:
            raise ValueError("限矩原值须在 0～1000 之间")

        data = struct.pack("<H", limit)

        self._protocol.write_registers(
            self._id,
            Register.TORQUE_LIMIT,
            data,
        )

    def set_acceleration(self, acceleration: int) -> None:
        """设置运动加速度。

        acceleration: 加速度原值，范围 0-254, 0 表示最大加速度。
        """

        if not 0 <= acceleration <= 254:
            raise ValueError("加速度原值须在 0-254 之间")

        data = struct.pack("<B", acceleration)

        self._protocol.write_registers(
            self._id,
            Register.ACCELERATION,
            data,
        )

    def set_speed(self, speed: int) -> None:
        """设置运行速度。

        speed: 位置模式下的速度上限原值，范围 0～32767。
        """

        if not 0 <= speed <= 32767:
            raise ValueError("速度原值须在 0～32767 之间")

        data = struct.pack("<H", speed)

        self._protocol.write_registers(
            self._id,
            Register.GOAL_SPEED,
            data,
        )

    def set_position(self, position: int) -> None:
        """设置目标位置。

        position: 单圈绝对目标位置，范围 0～4095，单位为编码器格。
        """

        if not 0 <= position <= 4095:
            raise ValueError("单圈位置须在 0～4095 之间")

        data = struct.pack("<H", position)

        self._protocol.write_registers(
            self._id,
            Register.GOAL_POSITION,
            data,
        )

    def move(
        self,
        position: int,
        speed: int,
        acceleration: int,
        *,
        mode: int,
    ) -> None:
        """按上层传入的模式下发运动指令，目前仅实现位置伺服模式。

        position: 单圈绝对目标位置，范围 0-4095。
        speed: 运行速度上限原值，范围 0-32767。
        acceleration: 加速度原值，范围 0-254。
        mode: 上层从 ServoState.mode 取得的当前运行模式。
        """

        servo_mode = ServoMode(mode)
        if servo_mode != ServoMode.POSITION:
            raise NotImplementedError(f"尚未实现 {servo_mode.name} 模式的 move()")

        self._move_position(position, speed, acceleration)

    def _move_position(self, position: int, speed: int, acceleration: int) -> None:
        """一次写入地址 41～47，位置模式下将 PWM 字段置零。"""

        if not 0 <= position <= 4095:
            raise ValueError("单圈位置须在 0-4095 之间")

        if not 0 <= speed <= 32767:
            raise ValueError("速度原值须在 0-32767 之间")

        if not 0 <= acceleration <= 254:
            raise ValueError("加速度原值须在 0-254 之间")

        data = struct.pack(
            "<BHHH",
            acceleration,
            position,
            0,
            speed,
        )

        self._protocol.write_registers(
            self._id,
            Register.ACCELERATION,
            data,
        )
