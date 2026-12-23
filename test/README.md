# 机械臂反馈、控制权与原位保持测试

## 离线验证

从 VLA-DataCenter 根目录执行。

```sh
uv run pytest -q test/test_cli.py test/test_arm_control.py test/test_arm_hold.py
uv run pytest -q -rs test/test_nero_virtual.py
uv run pytest -q -rs test/test_joint_api.py
uv run pytest -q -rs test/test_parameter_api.py test/test_parameter_driver.py
```

第一组验证左右臂配置选择、命令参数互斥、锁冲突、无运动指令检查、七轴目标冻结、故障中断和资源释放。第二组依赖 [项目指定的官方 SDK](../README.md#机械臂依赖)，用 python-can 的 VirtualBus 模拟不同版本的 NERO 控制器，检查各版本的驱动选择、固件应答、模式和七轴实际编码，并模拟发送队列满、网络断开时的停发保护。没有连接物理 CAN。

第三组通过 FastAPI TestClient 验证只读接口，给 NERO 解析器提供合成帧，模拟总线只有接收能力。检查左右通道、关节和法兰位姿的单位及顺序、持锁与释放、缺帧与超时。逐轴验证母线和电机电流的符号与单位、电压、温度、使能与各保护位，并核对高速和低速帧可分别缺失。位姿组异常时验证两个位姿字段同时为空，七轴保持可用。没有安装 SDK 时仍会验证服务可启动且反馈查询返回 503。

第四组检查手动读取的路由、按臂限频、控制锁独立性和异常恢复。模拟总线逐字节比对 16 帧与 SDK 打包的查询帧，验证参数单位、时间戳、缺帧、过期帧、超时及套接字关闭。

[运行环境测试](test_runtime.py) 验证 Runtime 实例及其生命周期。[机械臂管理器测试](test_arm_manager.py) 验证左右臂的配置和访问。[夹爪管理器测试](test_gripper_manager.py) 验证配置异常、状态可见性和反馈快照时效。

```sh
uv run pytest -q test/test_runtime.py test/test_arm_manager.py test/test_gripper_manager.py
```

以下测试覆盖双臂独立实例、控制会话、跟随中持锁回 HOME 和重新对位、设备反馈和夹爪故障清理。启动前按通道名顺序取得所需锁，持锁检查一次旧控制程序。锁冲突或初始化失败时应释放已取得的资源。运行期间保留逐轴持锁和反馈检查，跟随中回位和开始录制不重复扫描进程。

```sh
uv run pytest -q -rs test/test_arm_factory.py test/test_arm_mode.py
uv run pytest -q -rs test/test_collection.py test/test_collection_motion.py
uv run pytest -q test/test_gripper_shadow.py test/test_arm_gripper_integration.py
```

## ST3215 左爪驱动检查

从项目根目录运行 [夹爪驱动测试](gripper/probe_st3215_gripper.py)。先退出占用左爪串口的程序，核对站点配置。以下命令中只有 `read` 连接真机，只做通信检查和状态读取。

```sh
export VLA_GRIPPER_CONFIG="$HOME/.config/vla-datacenter/gripper.json"
.venv/bin/python test/gripper/probe_st3215_gripper.py read --execute
.venv/bin/python test/gripper/probe_st3215_gripper.py enable
.venv/bin/python test/gripper/probe_st3215_gripper.py disable
.venv/bin/python test/gripper/probe_st3215_gripper.py move-closed
```

使能沿用舵机已有的目标位置，即使目标、实测位置和反馈目标不同也允许使能，夹爪可能向原目标运动。失能可能松开物品。确认夹爪空载、人员离开夹持区后，按现场指令为单个动作追加 `--execute`。使能前检查位置模式、静止空载、故障、待执行指令和配置限矩。脚本只调用所选开关一次，退出时保留扭矩状态。若通信超时，先用 `read --execute` 核实状态。

`move-closed` 默认只预览。按现场指令加 `--execute` 后，脚本打开串口并调用一次 `gripper.move(0.0)`。本次实验将全闭目标从站点标定的 1921 格调整为 1700 格，速度上限为 100，加速度为 5。动作沿用舵机当前运行限矩，可能自动使能。脚本打印下发后的即时快照，随后关闭串口，不等待到位、不追加加压或失能指令。需要观察稳定后的反馈时单独执行 `read --execute`。

## ST3215 左爪协议检查

在项目根目录使用 `.venv/bin/python -m pytest -q test/utils` 运行离线测试。下列两个程序只调用串口链路和协议，省略 `--execute` 时只显示预览。现场先核对设备序列号、舵机 ID 和配置文件，退出其他串口控制进程。

```sh
export VLA_GRIPPER_CONFIG="$HOME/.config/vla-datacenter/gripper.json"
.venv/bin/python test/utils/probe_st3215_read.py --execute
.venv/bin/python test/utils/probe_st3215_torque.py enable
.venv/bin/python test/utils/probe_st3215_torque.py disable
```

第一条程序只发 PING 和 READ，返回地址 0～70 中的关键字段。后两行只预览。**使能可能引起运动，失能可能松开物品。** 确认夹爪空载、人员离开夹持区、急停可用后，按现场指令单独选择 `enable` 或 `disable` 并在相应命令末尾加 `--execute`。

使能前检查静止、负载、限矩以及地址 42、56、67 的位置是否一致。开关程序只写一次地址 40，随后回读，退出时保留写入状态。若应答超时，实际状态可能已改变，先执行只读检查核实。不要连续执行两种动作。

## 现场检查

以下命令用于接入真机，当前尚未做现场验证。先由现场操作员确认正确的机械臂、CAN 接口、固件和工作区状态。每条命令单独取得控制锁，连接前只检查一次已知的旧控制程序。所有使用协作锁的程序都需访问同一目录下的锁文件。操作期间请保持其他控制程序关闭，尤其是未使用共享锁的 `zerog.py`。

用 `--side` 指定一侧，程序从对应文件读取 CAN 通道并根据固件版本选择驱动。2080 的默认配置如下。

| 位置 | 配置 | CAN 通道 | 固件 | SDK 驱动 |
| --- | --- | --- | --- | --- |
| 左臂（从臂） | [left_arm.toml](../configs/left_arm.toml) | `can_nero_left` | 1.23 | `v121` |
| 右臂（主臂） | [right_arm.toml](../configs/right_arm.toml) | `can_nero_right` | 1.11 | `v111` |

下面的命令会打开所选通道、读取反馈并退出。程序要求控制器已处于 CAN 控制状态、没有故障，且七关节已使能并静止。

```sh
uv run vla-datacenter arm check --side left
uv run vla-datacenter arm check --side right
```

也可手动传入 `--channel` 和 `--firmware`，两个参数必须成对使用，不能与 `--side` 混用。两种选择方式都适用于 `check` 和 `hold`。`CHANNEL` 填实际接口名，`FW` 填 SDK 驱动名，1.11 选 `v111`，1.23 选 `v121`。其他版本参考[项目说明](../README.md#左右臂配置)。

```sh
uv run vla-datacenter arm check --channel "${CHANNEL:?}" --firmware "${FW:?}"
```

成功时输出 `control_checked` 和 `angles_rad`。程序退出时锁已经释放。失败时先检查占用和设备状态，不删除锁文件或绕过故障。

## 左臂显式请求 MIT

直接运行只显示目标配置。测试用内存总线验证 `MOVE_J` 保持不变和切换至 `MOVE_MIT` 两种情况。

```sh
.venv/bin/python test/probe_left_mit.py
.venv/bin/python -m pytest -q test/test_mit_probe.py test/test_nero_virtual.py
```

**以下命令会改变左臂控制模式，可能导致下坠。** 事先可靠支撑左臂，清空运动范围，确认急停可用，退出其他运动控制程序。仅在起始状态为 `MOVE_J` 时单次请求，不发送关节目标，不自动恢复模式。操作结束后继续支撑并核对实际状态。

```sh
.venv/bin/python test/probe_left_mit.py --execute
```

脚本显示 `0x151` 请求内容及随后 150 ms 内的 `0x2A1` 原始反馈和时间差。执行模式下收到 MIT 且未再退出时返回 0。未确认或异常返回非零。

## 现场保持

**下一条命令会给真机发送运动控制报文。** MIT 为低层控制模式，参数与负载会影响实际位置，可能出现下沉或振荡。执行前应确认设备有适当支撑、人员远离机械臂运动范围且现场急停可用。将 `SIDE` 设为已经核对过的 `left` 或 `right`。参见 [AgileX NERO 的 MIT 说明](https://github.com/agilexrobotics/pyAgxArm/blob/master/docs/nero/nero_api.md#single-joint-mit-control--move_mit)。

```sh
uv run vla-datacenter arm hold --side "${SIDE:?}" --duration 1 --execute
```

`--duration` 指持续发指令的秒数。机械臂须先由操作员切换到 CAN 和 MOVE_MIT。程序重新拿锁并核对实际固件，静止检查通过后冻结当前角度。成功时返回 `hold_finished` 和目标角度。模式反馈只能表明控制器报告了 MOVE_MIT，不能证明每条命令均已执行或机械臂绝对静止。

结束、异常或 Ctrl+C 时，程序停止继续发包、断开 CAN 并释放协作锁。该动作不等于失能、制动或急停。控制器可能继续执行最后的目标，退出后的姿态须由现场确认。
