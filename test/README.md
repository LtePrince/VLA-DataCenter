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

[CAN 链路测试](utils/test_can_link.py) 检查过滤、默认只读和释放行为。[NERO 协议测试](utils/test_nero_protocol.py) 核对不同固件解析的关节角与快照一致。[七轴使能与失能测试](arm/test_nero_power.py) 在内存总线上验证两个现场 SDK 版本，每次调用只发送一帧 `0x471`，逐轴反馈由虚拟控制器独立提供。测试还覆盖控制锁丢失、断连、发送错误和重复调用。

```sh
.venv/bin/python -m pytest -q -rs test/utils/test_can_link.py test/utils/test_nero_protocol.py test/arm/test_nero_power.py
```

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

[轨迹测试](runtime/test_trajectory.py) 检查双臂起点不同的插值、速度和加速度上限。[同步策略测试](gripper/test_gripper_sync.py) 用虚拟时间检查夹爪回差和延迟松开。[采样测试](runtime/test_sampling.py) 与[写入测试](utils/test_storage_writer.py) 分别检查图像去重和会话文件写入。

```sh
uv run pytest -q test/runtime/test_trajectory.py test/gripper/test_gripper_sync.py
uv run pytest -q test/runtime/test_sampling.py test/utils/test_storage_writer.py
```

### 2080 夹爪离线检查

[触发配置测试](gripper/test_trigger_config.py) 和[探测入口测试](gripper/test_probe_st3215_gripper.py) 检查配置兼容性、角度范围、文件权限及 `observe` 只读限制。[夹爪驱动测试](gripper/test_st3215_gripper.py) 和[标定测试](gripper/test_st3215_calibration.py) 使用模拟反馈，不连接设备。

[速度校正测试](gripper/test_st3215_speed.py) 用可控时钟检查计时范围、比例换算和异常失能。[内存串口测试](gripper/test_speed_calibration_pipeline.py) 从 HTTP 触发一次空爪校正，验证全闭时负载从 19.9% 升至 20% 才停止计时、只保存速度，以及重连后沿用新速度。

```sh
uv run pytest -q test/gripper/test_trigger_config.py test/gripper/test_probe_st3215_gripper.py
uv run pytest -q test/gripper/test_st3215_gripper.py test/gripper/test_st3215_calibration.py
uv run pytest -q test/gripper/test_st3215_speed.py test/gripper/test_speed_calibration_pipeline.py test/interfaces/test_gripper_calibration_api.py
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

`move-closed` 默认只预览。按现场指令加 `--execute` 后，脚本打开串口并调用一次 `gripper.grip()`。夹持目标取现场标定全闭点减 100 格（仓库示例为 287 − 100 = 187 格），速度上限和加速度取自配置（2080 仓库示例为 400 和 20）。脚本跳过 `initialize()`，沿用舵机当前运行限矩，可能自动使能。脚本打印下发后的即时快照，随后关闭串口，不等待到位、不按 `move()` 的 30% 负载阈值失能。即时快照不能证明已抓稳。需要观察稳定后的反馈时单独执行 `read --execute`。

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

## NERO 网页离线通信记录

在连接机械臂热点的电脑上打开本地终端，从 `VLA-DataCenter` 目录运行。脚本使用系统 Google Chrome 和 Node.js（本地验证版本为 24），无需安装 npm 包或使用 sudo。可在切网前先启动。独立窗口的临时用户目录在正常退出时删除。

```sh
node test/arm/capture_nero_web.mjs
```

1. 保持终端开启，连上机械臂 WiFi。回到终端按回车，在新窗口打开 `http://192.168.31.1/`。若未加载，确认网络后在该标签页刷新。
2. 在这个标签页登录，然后在终端按回车开始记录。已有的 WebSocket 连接也会继续记录。不要在其他浏览器窗口或平板操作。
3. 先只查看控制台页面，不要为了抓帧重复发送运动命令。输入 `m` 并回车可插入时间标记和查看计数。脚本不会拦截网页实际发出的命令。
4. 在终端直接按回车结束，查看打印的 `~/Downloads/nero-web-*.jsonl` 路径。记录中可用 Ctrl+C 结束。恢复网络后，检查文件再分享。程序不自动上传。

日志限于该标签页与 `192.168.31.1` 各端口的应用层通信。每行包含 UTC 时间、相对毫秒数 `ms` 和事件名。按 `id` 关联 HTTP 请求、状态和可用的 JSON 或纯文本响应，以及 WebSocket 的双向消息。响应正文异步读取，分析时按 `ms` 排序。`script_hint` 仅列出同站已加载脚本里匹配的控制标识符和路径，不能证明这些指令已实际执行。日志不包含原始 WiFi 帧、机械臂内部 CAN 帧或其他设备的请求。

按回车开始前不记录通信正文。脚本跳过常见登录路径，不保存请求头或响应头，遮盖常见密码、Token 等字段。单条正文超过 128 KiB 时可能省略。自定义字段和 Base64 二进制消息可能含敏感信息，分享前请检查。

离线单元测试可运行 `node --test test/arm/test_nero_web_capture.mjs`，仅模拟浏览器事件。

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
