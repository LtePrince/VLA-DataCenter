"""ST3215 舵机寄存器地址与控制值。"""

from enum import IntEnum


class Register(IntEnum):
    """飞特 STS 内存表中的十进制字节地址。

    枚举值为字段的起始地址，注释中的 B 表示字节。双字节字段低字节在前。
    位置以编码器计数为单位，分辨率倍率为 1 时每圈 4096 格。
    """

    # 版本信息（0～4，只读）
    FIRMWARE_MAJOR = 0  # 1 B，固件主版本号
    FIRMWARE_MINOR = 1  # 1 B，固件次版本号
    ENDIANNESS = 2  # 1 B，字节序标识，0 表示小端
    SERVO_MAJOR = 3  # 1 B，舵机主版本号，项目将 3～4 合读为型号标识
    SERVO_MINOR = 4  # 1 B，舵机次版本号

    # EEPROM 配置（5～39，读写，掉电保存由 EEPROM_LOCK 控制）
    ID = 5  # 1 B，总线上的舵机 ID，单播范围 0～253
    BAUD_RATE = 6  # 1 B，波特率档位，0 对应 1 Mbps
    RESERVED_7 = 7  # 1 B，STS 系列预留
    RESPONSE_LEVEL = 8  # 1 B，0 仅应答 PING 和 READ，1 也应答单播 WRITE
    MIN_POSITION = 9  # 2 B，位置下限，单位为格
    MAX_POSITION = 11  # 2 B，位置上限，上下限均为 0 时进入多圈模式
    MAX_TEMPERATURE = 13  # 1 B，过热保护阈值，单位为 ℃
    MAX_VOLTAGE = 14  # 1 B，过压保护阈值，每格 0.1 V
    MIN_VOLTAGE = 15  # 1 B，欠压保护阈值，每格 0.1 V
    MAX_TORQUE = 16  # 2 B，上电时赋给 TORQUE_LIMIT，0～1000 对应 0～100%
    # PHASE 的 bit 2 选择速度单位（0 为 0.732 rpm，1 为 0.0146 rpm）。
    # bit 3 决定速度指令为 0 时停止（0）或以最高速度运行（1）。
    PHASE = 18  # 1 B，驱动方向、速度单位、位置反馈方向等配置位
    UNLOAD_MASK = 19  # 1 B，触发自动卸力的故障位，位定义同 STATUS
    LED_ALARM_MASK = 20  # 1 B，触发 LED 报警的故障位，位定义同 STATUS
    POSITION_P = 21  # 1 B，位置环比例增益
    POSITION_D = 22  # 1 B，位置环微分增益
    POSITION_I = 23  # 1 B，位置环积分增益
    MIN_START_TORQUE = 24  # 1 B，最小启动扭矩，每格 0.1%
    INTEGRAL_LIMIT = 25  # 1 B，积分上限为寄存器值的 4 倍，0 关闭限制
    POSITIVE_DEADBAND = 26  # 1 B，正向位置死区，单位为格
    NEGATIVE_DEADBAND = 27  # 1 B，负向位置死区，单位为格
    OVERCURRENT_THRESHOLD = 28  # 2 B，过流保护阈值，每格 6.5 mA
    ANGLE_RESOLUTION = 30  # 1 B，编码器角度分辨率倍率
    POSITION_OFFSET = 31  # 2 B，编码器零点偏移，使用舵机专用偏移编码
    MODE = 33  # 1 B，0 位置伺服，1 恒速，2 开环 PWM，3 步进
    OVERLOAD_HOLD_TORQUE = 34  # 1 B，过载保护后的保持扭矩，每格 1%
    OVERLOAD_TIME = 35  # 1 B，触发过载保护所需的持续时间，每格 10 ms
    OVERLOAD_THRESHOLD = 36  # 1 B，启动过载计时的扭矩阈值，每格 1%
    SPEED_P = 37  # 1 B，恒速模式的速度环比例增益
    OVERCURRENT_TIME = 38  # 1 B，触发过流保护所需的持续时间，每格 10 ms
    SPEED_I = 39  # 1 B，恒速模式的速度环积分增益

    # SRAM 控制（40～55，读写，掉电丢失）
    TORQUE_ENABLE = 40  # 1 B，0 卸力，1 使能，2 阻尼，写 128 将当前位置校为 2048
    ACCELERATION = 41  # 1 B，加减速度，每格 8.79°/s²，0 使用最大加速度
    GOAL_POSITION = 42  # 2 B，目标位置，单位为格，bit 15 表示方向
    GOAL_PWM = 44  # 2 B，开环 PWM 占空比，每格 0.1%，bit 10 表示方向
    GOAL_SPEED = 46  # 2 B，运行速度，bit 15 表示方向，单位由 PHASE 决定
    TORQUE_LIMIT = 48  # 2 B，运行限矩，0～1000 对应 0～100%
    RESERVED_50_54 = 50  # 5 B，地址 50～54 未定义
    EEPROM_LOCK = 55  # 1 B，0 允许 EEPROM 写入掉电保存，1 仅当次生效

    # SRAM 反馈（56～72，只读）
    PRESENT_POSITION = 56  # 2 B，实测位置，步进模式下为步差，bit 15 表示方向
    PRESENT_SPEED = 58  # 2 B，实测速度，bit 15 表示方向，单位由 PHASE 决定
    PRESENT_LOAD = 60  # 2 B，电机驱动占空比，每格 0.1%，bit 10 表示方向
    PRESENT_VOLTAGE = 62  # 1 B，当前供电电压，每格 0.1 V
    PRESENT_TEMPERATURE = 63  # 1 B，舵机内部温度，单位为 ℃
    ASYNC_WRITE = 64  # 1 B，1 表示有待执行的异步写指令
    # bit 0、1、2、3、5 依次表示电压、磁编码器、温度、电流、负载异常。
    STATUS = 65  # 1 B，故障位掩码，0 表示无故障
    MOVING = 66  # 1 B，0 静止，1 运动中
    FEEDBACK_GOAL = 67  # 2 B，舵机内部当前目标位置，可能与 GOAL_POSITION 不同
    PRESENT_CURRENT = 69  # 2 B，电机相电流，每格 6.5 mA，bit 15 表示方向
    RESERVED_71_72 = 71  # 2 B，地址 71～72 未定义

    # 出厂参数（80～86，只读，STS 内存表未列出 73～79）
    MOVING_SPEED_THRESHOLD = 80  # 1 B，判定运动状态的速度阈值
    DTS = 81  # 1 B，出厂时间参数 DTs，单位为 ms
    SPEED_UNIT_FACTOR = 82  # 1 B，速度单位换算系数
    MIN_SPEED = 83  # 1 B，速度下限，单位由 PHASE 决定
    MAX_SPEED = 84  # 1 B，速度上限，单位由 PHASE 决定
    ACCELERATION_LIMIT = 85  # 1 B，加速度上限
    ACCELERATION_MULTIPLIER = 86  # 1 B，加速度指令为 0 时生效的倍率


class ServoMode(IntEnum):
    """Register.MODE 的单字节运行模式值。"""

    POSITION = 0x00  # 位置伺服模式
    VELOCITY = 0x01  # 恒速电机模式
    PWM = 0x02  # PWM 开环模式
    STEP = 0x03  # 步进模式


class TorqueSwitch(IntEnum):
    """Register.TORQUE_ENABLE 的单字节使能和失能值。"""

    DISABLE = 0x00  # 失能，关闭扭矩输出
    ENABLE = 0x01  # 使能，打开扭矩输出


class EEPROMLock(IntEnum):
    """Register.EEPROM_LOCK 的单字节写入锁标志。"""

    UNLOCK = 0x00  # 允许后续 EEPROM 配置写入掉电保存
    LOCK = 0x01  # 后续 EEPROM 配置写入仅当次生效
