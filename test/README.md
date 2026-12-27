# VLA-DataCenter 离线测试与机械臂现场检查

## 离线验证

从 VLA-DataCenter 根目录运行 `uv run pytest -q -rs` 执行全部离线测试。也可以按目录运行，例如 `uv run pytest -q test/gripper/`。

| 目录 | 覆盖范围 |
| --- | --- |
| [arm/](arm/) | 机械臂配置、控制锁、初始化、模式切换与虚拟 CAN |
| [gripper/](gripper/) | 夹爪驱动、标定、右爪触发与左爪执行 |
| [cameras/](cameras/) | 相机工厂、预览与采集 |
| [interfaces/](interfaces/) | CLI 和 HTTP 接口 |
| [runtime/](runtime/) | 运行环境、采集会话、双臂运动与夹爪联调 |
| [utils/](utils/) | 串口链路与 ST3215 通信协议 |

### 串口链路与协议

两组测试均使用模拟串口，无需接入夹爪。链路测试检查配置、连接生命周期、短写、分段读取的总时限和事务互斥。协议测试使用固定报文检查编解码、回显、校验失败和丢应答。

```sh
uv run pytest -q test/utils/test_serial_link.py
uv run pytest -q test/utils/test_st3215_protocol.py
```

### 机械臂与采集流程

```sh
uv run pytest -q test/interfaces/test_cli.py test/arm/test_arm_control.py test/arm/test_arm_hold.py
uv run pytest -q -rs test/arm/test_nero_virtual.py
uv run pytest -q -rs test/interfaces/test_joint_api.py
uv run pytest -q -rs test/interfaces/test_parameter_api.py test/arm/test_parameter_driver.py
```

第一组验证左右臂配置选择、命令参数互斥、锁冲突、无运动指令检查、七轴目标冻结、故障中断和资源释放。第二组依赖 [项目指定的官方 SDK](../README.md#机械臂依赖)，用 python-can 的 VirtualBus 模拟不同版本的 NERO 控制器，检查各版本的驱动选择、固件应答、模式和七轴实际编码，并模拟发送队列满、网络断开时的停发保护。没有连接物理 CAN。

第三组通过 FastAPI TestClient 验证只读接口，给 NERO 解析器提供合成帧，模拟总线只有接收能力。检查左右通道、关节和法兰位姿的单位及顺序、持锁与释放、缺帧与超时。逐轴验证母线和电机电流的符号与单位、电压、温度、使能与各保护位，并核对高速和低速帧可分别缺失。位姿组异常时验证两个位姿字段同时为空，七轴保持可用。没有安装 SDK 时仍会验证服务可启动且反馈查询返回 503。

第四组检查手动读取的路由、按臂限频、控制锁独立性和异常恢复。模拟总线逐字节比对 16 帧与 SDK 打包的查询帧，验证参数单位、时间戳、缺帧、过期帧、超时及套接字关闭。

[运行环境测试](runtime/test_runtime.py) 验证 Runtime 实例及其生命周期。[机械臂管理器测试](arm/test_arm_manager.py) 验证左右臂的配置和访问。[夹爪管理器测试](gripper/test_gripper_manager.py) 验证配置异常、状态可见性和反馈快照时效。

```sh
uv run pytest -q test/runtime/test_runtime.py test/arm/test_arm_manager.py test/gripper/test_gripper_manager.py
```

单独验证 [ArmManager 的模式切换](arm/test_arm_manager_transitions.py) 时，使用项目指定的 pyAgxArm 编解码和内存模拟 CAN。无需启动 HTTP 服务或连接设备。

```sh
.venv/bin/python -m pytest -v -rs test/arm/test_arm_manager_transitions.py
```

左右臂各从 CAN / WEB 与 MOVE_J / MOVE_MIT 的四种组合出发，分别请求四种目标。每侧检查 12 次有效切换的单次发帧和反馈，4 次同模式请求须拒绝且不发帧。另模拟固件查询期间原模式变化、控制器未执行请求，确认失败后不重发并释放控制锁。未安装 SDK 或 python-can 时这组测试会跳过。

以下测试覆盖双臂独立实例、控制会话、跟随中持锁回 HOME 和重新对位、设备反馈和夹爪故障清理。启动前按通道名顺序取得所需锁，持锁检查一次旧控制程序。锁冲突或初始化失败时应释放已取得的资源。运行期间保留逐轴持锁和反馈检查，跟随中回位和开始录制不重复扫描进程。

```sh
uv run pytest -q -rs test/arm/test_arm_factory.py test/arm/test_arm_mode.py
uv run pytest -q -rs test/runtime/test_collection.py test/runtime/test_collection_motion.py
uv run pytest -q test/gripper/ test/runtime/test_arm_gripper_integration.py
```

### 2080 夹爪离线检查

[触发配置测试](gripper/test_trigger_config.py) 和[探测入口测试](gripper/test_probe_st3215_gripper.py) 检查配置兼容性、角度范围、文件权限及 `observe` 只读限制。[夹爪驱动测试](gripper/test_st3215_gripper.py) 和[标定测试](gripper/test_st3215_calibration.py) 使用模拟反馈，不连接设备。

```sh
uv run pytest -q test/gripper/test_trigger_config.py test/gripper/test_probe_st3215_gripper.py
uv run pytest -q test/gripper/test_st3215_gripper.py test/gripper/test_st3215_calibration.py
```

核对[跟随流程](../docs/implement/architecture.md#夹爪触发与执行)时，启动、重连和回 HOME 后恢复都应等待 5 秒和右爪回到 56.49° ± 1°，随后左爪初始化并张开。启动、回 HOME 和人工停止不额外等待松开计时。**这套控制流程尚未经过真机联调。**

用模拟手柄和单调时钟检查 `trigger.release_delay_s=1.0` 的边界。

- 抓取后首次收到 ≥ 24.26° 的新帧开始计时。恰好 1 秒时仍应保持原目标，双臂继续跟随，样本中 `grip_requested=false`、`release_pending=true`。
- 中间角度延续原状态，≤ 19.5° 取消计时。再次松开须重新计时。仅当时间严格超过 1 秒且收到新鲜帧时才允许卸力、张开。重复帧及断连不能触发松开。
- 张开中只保留最新意图。若此时正常停止，双臂持位等待已下发的张开动作完成。

## ST3215 左爪驱动检查

从项目根目录运行[夹爪驱动探测脚本](gripper/probe_st3215_gripper.py)。先退出占用左爪串口的程序，对照[新版站点配置](../configs/gripper_2080.json) 核对设备和标定。旧连续跟随配置会被拒绝。文件须归当前用户或 root 所有，组和其他用户不可写，建议权限 `0600`。`observe` 仅允许 `read`，未标定时显示原始计数，开度为 `None`。以下命令中只有 `read` 连接真机，只做通信检查和状态读取。

```sh
export VLA_GRIPPER_CONFIG="$HOME/.config/vla-datacenter/gripper.json"
.venv/bin/python test/gripper/probe_st3215_gripper.py read --execute
.venv/bin/python test/gripper/probe_st3215_gripper.py enable
.venv/bin/python test/gripper/probe_st3215_gripper.py disable
.venv/bin/python test/gripper/probe_st3215_gripper.py move-closed
```

使能沿用舵机已有的目标位置，即使目标、实测位置和反馈目标不同也允许使能，夹爪可能向原目标运动。失能可能松开物品。确认夹爪空载、人员离开夹持区后，按现场指令为单个动作追加 `--execute`。使能前检查位置模式、静止空载、故障、待执行指令和配置限矩。脚本只调用所选开关一次，退出时保留扭矩状态。若通信超时，先用 `read --execute` 核实状态。

`move-closed` 默认只预览。按现场指令加 `--execute` 后，脚本打开串口并调用一次 `gripper.grip()`。夹持目标为 1700 格，原标定全闭点保持 1921 格，速度上限和加速度取自配置（2080 为 200 和 10）。脚本跳过 `initialize()`，沿用舵机当前运行限矩，可能自动使能。脚本打印下发后的即时快照，随后关闭串口，不等待到位、不按 5% 负载阈值失能。即时快照不能证明已抓稳。需要观察稳定后的反馈时单独执行 `read --execute`。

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

## 单臂 SDK 模式切换矩阵

[现场脚本](arm/probe_sdk_modes.py) 直接调用 NERO SDK 的 `set_motion_mode`，独立于 HTTP 和面板。默认左臂、速度比例 10%。下面的预览只打印配置和示例路线，既不连接 CAN，也不发送固件查询。

```sh
cd /home/chang/alvin/umall/VLA-DataCenter
.venv/bin/python test/arm/probe_sdk_modes.py
```

**现场执行会切换控制来源和运动模式，机械臂可能突然移动或下坠。** 先停止影子、回 HOME、录制以及其他 CAN 或 WEB 控制，确认七轴已使能且静止，可靠支撑机械臂，清空运动范围并备好急停。脚本不使能、不失能、不控制夹爪。默认不发关节目标。已有 DataCenter 服务可保持空闲。

```sh
.venv/bin/python test/arm/probe_sdk_modes.py --execute
```

脚本独占所选通道并查询一次固件，按实测起点安排路线。每步核对屏幕上的起点和目标，输入 `y` 再回车才发送该步。直接回车停止，Ctrl+C 中断。停止后不补发、不恢复模式，不等同于急停。结束后继续支撑，查看现场状态。速度比例随模式指令写入，控制器状态帧没有对应回读字段。

| 参数 | 范围 |
| --- | --- |
| 默认 | 4 种组合之间全部 12 个有向切换，成功走完会自然回到起点 |
| `--basic` | CAN 和 WEB 下分别 J ↔ MIT，J 和 MIT 下分别 CAN ↔ WEB，共 8 项 |
| `--case can-mit can-j` | 只从 CAN + MIT 请求 CAN + J，起点不符就退出。可换成任意两个不同状态，另两个为 `web-j`、`web-mit` |
| `--hold-once` | 只与 `--case` 搭配，用于 J ↔ MIT，目标来源须为 CAN。模式帧后立即发送一组七轴实测原位目标 |
| `--side right` | 仅选右臂作对照，默认只测左臂 |
| `--speed 50` | 指定 1 到 100 的整数百分比，50 与当前面板默认值一致 |

所有选项都需要加 `--execute` 才会连接设备。终端显示每步的 TX、状态帧数、首次匹配延迟、150 ms 内末帧和 2 秒末帧。模式已经变成 J 但仍未到位时，记录模式匹配并停止后续测试。稳定保持原模式时，可逐步确认其他未测方向。异常、意外组合、反馈中断或回退时中止。

运行记录按行写入 `~/.local/state/vla-datacenter/mode-probe/<时间>-<侧别>.jsonl`，启动时打印具体位置。每条 `transition` 的 `tx` 为 SDK 发送的 0x151 载荷，`before_rx` 为请求前的 0x2A1，`frames` 为请求后各帧的相对毫秒数和十六进制载荷。可将该文件用于离线排查。中断时保留已完成项和可获取的部分帧。未测项单独列出，不会记成通过。

### 单次原位目标对照

用相同的起点和目标对比只发模式帧与追加一组关节目标。以下命令仅预览，现场执行需另加 `--execute`，逐次确认。脚本不会自动进入起点或执行反向切换。

```sh
.venv/bin/python test/arm/probe_sdk_modes.py --case can-mit can-j --hold-once
.venv/bin/python test/arm/probe_sdk_modes.py --case can-j can-mit --hold-once
```

确认后再次检查静止状态并固定实测七轴角。进入 J 时调用一次 `move_j`，进入 MIT 时逐轴调用一次 `move_mit`。**每次只发一组目标，不持续持位，不能保证机械臂不动。** 日志中的 `hold_angles_rad` 是实测目标，`hold_tx` 记录各帧 ID、载荷和相对模式帧的发送时间（毫秒），`max_drift_deg` 为观察期间采样到的最大关节角偏移。中断时看 `interrupted.partial` 中已经发送的帧。

### 左臂 J1 单关节 MIT 对照

以下命令仅预览。每次实际执行需另加 `--execute` 并在现场确认。前三条要求 CAN + J，最后一条要求 WEB + J。均须已到位，七轴已使能且静止，停止网页和其他控制，控制范围内无人，可靠支撑机械臂并备好急停。只发 J1 也可能影响其他关节。每条命令只进行一次试验，不自动准备起点、补发或恢复模式。若有异常，停止后续试验。

```sh
.venv/bin/python test/arm/probe_sdk_modes.py --j1-mit direct
.venv/bin/python test/arm/probe_sdk_modes.py --j1-mit explicit
.venv/bin/python test/arm/probe_sdk_modes.py --j1-mit auto
.venv/bin/python test/arm/probe_sdk_modes.py --j1-mit direct --j1-source web
```

`--j1-source web` 只改变起点和预期反馈，仍由外部 CAN 发送目标。核对 `0x2A1` 中的来源和运动模式，结果仅反映外部 CAN 直发，不能推断网页接口的执行过程。

确认后重新读取 J1 实测弧度。每组只发一帧 J1 目标 `0x15A`，采用 `kp=10`、`kd=0.8`、零目标速度和零前馈。direct 和 explicit 关闭自动切换，仅 explicit 手动调用一次 `set_motion_mode("mit")`。auto 开启并回读 SDK 自动切换开关，只调用一次 `move_mit`。显式组和自动组均要求先发模式帧，默认速度比例均为 10%。直发组的 `tx` 为空，`sent_at` 从 J1 目标提交算起，其余两组从模式帧提交算起。日志的 `before_angles_rad` 保存七轴起点，`hold_angles_rad` 仅含 J1。

## 左臂显式请求 MIT

直接运行只显示目标配置。测试用内存总线验证 `MOVE_J` 保持不变和切换至 `MOVE_MIT` 两种情况。

```sh
.venv/bin/python test/probe_left_mit.py
.venv/bin/python -m pytest -q test/arm/test_mit_probe.py test/arm/test_nero_virtual.py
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
