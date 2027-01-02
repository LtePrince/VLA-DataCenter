# 代码架构与接口

[项目首页](../../README.md) · [业务功能](../design/features.md) · [机械臂测试](../../test/README.md)

## 包结构与调用方向

参考 [3D-PDSE](https://github.com/LtePrince/3D-PDSE/tree/2f0674f47f8e9794858955a6d1f6b224a9385f06/src/pdse) 的可安装 Python 包、入口分离、运行流程与相机输入分层。设备驱动单独放在 `drivers/`，便于隔离厂商 SDK 与操作系统资源。

```text
configs/
├── left_arm.toml            左从臂通道及固件版本
├── right_arm.toml           右主臂通道及固件版本
└── gripper_2080.json        2080 夹爪标定与跟随参数
src/vla_datacenter/
├── __main__.py              python -m vla_datacenter
├── configs/arms.py          读取左右臂配置、校验通道及选择 SDK 驱动
├── configs/data.py          录制与数据管理共用的采集根目录
├── configs/home.py          HOME 内置点与本机配置路径
├── configs/gripper.py       可选的夹爪配置与标定
├── configs/st3215gripper.py 单个 ST3215 夹爪的机械标定与运动参数
├── cli/main.py              serve、arm check、arm hold
├── api/
│   ├── app.py               创建 FastAPI 实例并管理 Runtime 生命周期
│   ├── dependencies.py      为路由注入当前运行环境中的管理器
│   ├── validation.py        共享的同源、查询参数和 JSON 请求校验
│   ├── joints.py            七轴反馈和手动参数查询，校验左右臂
│   ├── arm_mode.py          单臂初始化和人工模式切换接口
│   ├── gripper.py           左夹爪标定、预览与保存接口
│   ├── collection.py、home.py  采集命令、流和配置
│   ├── data.py              采集记录列表、下载与删除接口
│   ├── replay.py            左臂和左夹爪回放的启动、查询与停止
│   └── health.py            进程健康检查
├── runtime/
│   ├── core.py              Runtime 装配管理器并协调退出
│   ├── resources.py         操作互斥、任务占用与控制锁检查
│   ├── status.py            汇总采集台只读状态
│   ├── devices.py           显式连接与逆序释放
│   ├── arm/                 单臂访问、初始化、持位、模式切换与就绪检查
│   ├── motion/              统一调度影子跟随、回 HOME 与左臂回放
│   │   ├── manager.py       运动任务、启动停止、控制锁与状态
│   │   ├── pair.py          双臂连接与锁的管理
│   │   ├── control.py       单臂和双臂的 MIT 控制、反馈确认与低速移动
│   │   ├── trajectory.py    轨迹插值与 50 Hz 帧调度
│   │   ├── home.py          回 HOME 流程
│   │   ├── home_config.py   HOME 配置读写与版本核对
│   │   ├── shadow.py        影子跟随流程
│   │   ├── gravity.py       主臂重力补偿
│   │   └── replay.py        左臂轨迹检查、首帧接近与逐帧回放
│   ├── gripper/             标定、手柄同步、左爪执行线程与回位配合
│   ├── camera/              相机启停、共享帧与画面流
│   ├── collection/          快照、录制会话、样本组装与写线程
│   └── data/                已采集会话查询、轨迹读取、视频、标签、下载与删除
├── types/
│   ├── arm.py               控制状态与采样、关节反馈、参数、快照角度组
│   ├── nero.py              NERO 状态枚举、现场限位与控制值
│   ├── home.py              HOME 角度校验、预设点与配置快照
│   ├── data.py              采集清单、记录和磁盘信息
│   ├── frames.py            单路数据与帧组
│   └── st3215.py            ST3215 寄存器地址与控制值枚举
├── utils/
│   ├── control_lock.py      按 CAN 通道加锁、检查旧进程与观察锁表
│   ├── storage/             HOME 文件、录制写入、磁盘统计、清单、归档和删除
│   ├── communication/can_link.py     临时 SocketCAN 连接、帧过滤与读写权限
│   ├── protocol/nero_protocol.py     NERO 帧编解码与 SDK 解析器
│   ├── communication/serial_link.py  通用串口连接、字节收发和事务锁
│   └── protocol/st3215_protocol.py   ST3215 编解码、收发与回显校验
├── inputs/cameras/
│   ├── base.py              Camera 协议
│   ├── x3.py、gemini.py     两个相机驱动
│   ├── x3_h264.py          X3 低延迟码流检查与序列参数集替换
│   └── factory.py           CameraFactory
└── drivers/
    ├── base.py              DeviceDriver 协议
    ├── arm/
    │   ├── base.py、factory.py  单臂接口、初始化与末端能力、驱动工厂
    │   └── nero/
    │       ├── driver.py    NeroArm 连接、状态、使能、失能与 MIT 指令
    │       ├── sdk.py       pyAgxArm 适配、发送保护、反馈缓存访问
    │       ├── state.py     主动控制连接的状态与运动采样校验
    │       ├── limits.py    现场限位与 SDK 限位的交集
    │       ├── feedback.py  被动读取状态与关节、法兰反馈
    │       ├── snapshot.py  快照期间按图像时间匹配双臂角度
    │       ├── parameters.py  电机参数查询与应答匹配
    │       ├── mode.py      人工模式请求与反馈确认
    │       └── diagnostics.py  独立 MIT 模式请求诊断
    └── gripper/
        ├── base.py          夹爪与手柄接口、不可变反馈快照
        ├── agx.py           右主夹爪的 CAN 反馈
        ├── st3215servo.py   ST3215 舵机连接、状态读取、运行模式与扭矩控制
        └── st3215gripper.py ST3215 夹爪连接、参数同步、开度控制与状态快照
```

[pyproject.toml](../../pyproject.toml) 将 `vla-datacenter` 注册到 [cli.main:main](../../src/vla_datacenter/cli/main.py)。`python -m vla_datacenter` 调用相同入口。`serve` 才加载 Uvicorn 并调用 [create_app](../../src/vla_datacenter/api/app.py)。[src/main.py](../../src/main.py) 保留旧启动命令 `uv run uvicorn src.main:app`。CLI 的机械臂命令在独立进程内运行，不经 HTTP。

## Runtime 与管理器

[Runtime](../../src/vla_datacenter/runtime/core.py) 独立于 FastAPI，负责创建管理器并注入各自需要的依赖。创建运行环境时加载左右臂配置，不打开 CAN、串口或相机。以下代码可在本地读取双臂通道。

```python
from vla_datacenter.runtime import Runtime

with Runtime() as runtime:
    arms = runtime.arm_manager
    print(arms.left.config.channel, arms.right.config.channel)
```

| Runtime 属性 | 职责 |
| --- | --- |
| [arm_manager](../../src/vla_datacenter/runtime/arm/manager.py) | 分别管理 `left` 和 `right`，按侧读取反馈、查询参数、初始化和切换模式。双臂任务使用同一组配置检查就绪条件 |
| [gripper_manager](../../src/vla_datacenter/runtime/gripper/manager.py) | 管理左爪标定，按需创建双爪跟随、回位或左爪独立控制所需的对象，发布最新的左爪反馈 |
| [camera_manager](../../src/vla_datacenter/runtime/camera/manager.py) | 管理预览启停，向网页和录制会话提供同一个 `CameraHub` 的帧 |
| [motion_manager](../../src/vla_datacenter/runtime/motion/manager.py) | 管理 HOME 配置和运动任务。影子跟随、回 HOME 与左臂回放共用运动线程入口和停止信号 |
| [collection_manager](../../src/vla_datacenter/runtime/collection/manager.py) | 生成单次快照，启停录制，接收运动样本并配对相机帧，跟踪保存结果 |
| [data_manager](../../src/vla_datacenter/runtime/data/manager.py) | 接收采集状态查询函数和 Storage 实例，协调会话查询、轨迹读取、视频回放、标签修改、下载与删除 |
| [resource_manager](../../src/vla_datacenter/runtime/resources.py) | 协调互斥操作，检查任务占用和 CAN 控制锁归属。跨进程锁由 [control_session](../../src/vla_datacenter/utils/control_lock.py) 管理 |

HTTP 服务以单进程部署。[应用生命周期](../../src/vla_datacenter/api/app.py) 启动时创建一个 `Runtime`，通过 lifespan 让不同请求共享该实例。[get_runtime](../../src/vla_datacenter/api/dependencies.py) 从 `request.state.runtime` 取得运行环境，路由用 `Depends` 声明所需管理器。服务退出时拒绝新操作，通知运动和录制线程结束，等待归档后释放相机。各进程的运行环境彼此独立，CLI 无法直接读取服务的线程或录制会话。

### 按操作查找代码

各业务包以 `manager.py` 为入口。单臂与双臂任务共用机械臂配置，任一时刻只运行一个运动线程。要跟踪一次页面操作，可以从相应的管理器方法往下读。

| 操作 | 入口 | 后续调用 |
| --- | --- | --- |
| 关节状态、参数查询 | `ArmManager.read_joints()`、`query_parameters()` | [ArmEndpoint](../../src/vla_datacenter/runtime/arm/endpoint.py) 按侧选择配置，分别交给 [feedback](../../src/vla_datacenter/runtime/arm/feedback.py) 和 [parameters](../../src/vla_datacenter/runtime/arm/parameters.py) |
| 单臂初始化、切换模式 | `ArmManager.initialize_arm()`、`switch_mode()` | [initialization](../../src/vla_datacenter/runtime/arm/initialization.py) 和 [mode](../../src/vla_datacenter/runtime/arm/mode.py) 各自管理单臂操作。[readiness](../../src/vla_datacenter/runtime/arm/readiness.py) 集中检查双臂任务的启动条件 |
| 启停影子模式 | `MotionManager.start_shadow()`、`stop_shadow()` | [MotionPair](../../src/vla_datacenter/runtime/motion/pair.py) 持有双臂连接和控制锁。[ShadowController](../../src/vla_datacenter/runtime/motion/shadow.py) 逐周期跟随，调用 [MotionControl](../../src/vla_datacenter/runtime/motion/control.py) 检查反馈、计算重力补偿并发送目标 |
| 设置 HOME、执行回位 | `MotionManager.set_home()`、`return_home()` | [home_config](../../src/vla_datacenter/runtime/motion/home_config.py) 核对版本与占用，交给 [utils/storage/home.py](../../src/vla_datacenter/utils/storage/home.py) 读写文件。[HomeController](../../src/vla_datacenter/runtime/motion/home.py) 通过 [trajectory](../../src/vla_datacenter/runtime/motion/trajectory.py) 计算轨迹，复用同一套双臂控制 |
| 夹爪同步、标定 | `GripperManager.create_pair()`、`calibration` | [GripperPair](../../src/vla_datacenter/runtime/gripper/pair.py) 将新鲜手柄反馈交给 [GripperSync](../../src/vla_datacenter/runtime/gripper/sync.py) 计算夹紧、等待或张开意图。[GripperWorker](../../src/vla_datacenter/runtime/gripper/worker.py) 执行左爪动作。[calibration](../../src/vla_datacenter/runtime/gripper/calibration.py) 运行独立的标定任务 |
| 预览、下载快照 | `CameraManager.set_preview()`、`mjpeg()`、`CollectionManager.snapshot()` | [CameraHub](../../src/vla_datacenter/runtime/camera/hub.py) 维护相机线程和最新帧，[preview](../../src/vla_datacenter/runtime/camera/preview.py) 输出画面流，[snapshot](../../src/vla_datacenter/runtime/collection/snapshot.py) 将新画面与双臂反馈打包 |
| 开始、停止采集 | `CollectionManager.start()`、`stop()` | [Recording](../../src/vla_datacenter/runtime/collection/recording.py) 管理队列与写线程，[sampling](../../src/vla_datacenter/runtime/collection/sampling.py) 校验帧龄、组装样本、按路去重。[StorageWriter](../../src/vla_datacenter/utils/storage/writer.py) 创建目录并写入清单、图像和样本 |
| 管理已采集数据 | `DataManager` 的会话操作 | [playback](../../src/vla_datacenter/runtime/data/playback.py) 生成回放时间轴。文件访问、归档和删除交给 [Storage](../../src/vla_datacenter/utils/storage/storage.py) |
| 左臂关节回放 | `MotionManager.start_replay()`、`replay_status()`、`stop_replay()` | [回放流程](../../src/vla_datacenter/runtime/motion/replay.py) 复用 [MotionControl](../../src/vla_datacenter/runtime/motion/control.py) 和 [GripperWorker](../../src/vla_datacenter/runtime/gripper/worker.py)，只连接左臂和左夹爪 |

影子模式中执行回位时，`MotionManager` 把请求交给正在跟随的线程。`HomeController` 先调用 `ShadowController.pause()`，复用原有连接、控制锁和夹爪线程。到位并处理完左爪后，复核双臂对齐，再调用 `resume()` 恢复跟随。独立回位使用同一套轨迹算法，完成后结束运动任务。

[Runtime](../../src/vla_datacenter/runtime/core.py) 把 `CollectionManager` 作为 `MotionSink` 注入运动管理器。运动线程每轮传入获取反馈的函数和夹爪样本，只有录制中的 `on_sample()` 才取双臂反馈和相机帧并入队。采集管理器通过注入的 `get_home` 读取会话起始配置，数据管理器通过 `CollectionManager.status` 判断会话是否仍在录制或保存。

## 左臂六点标定

[标定路由](../../src/vla_datacenter/api/calibration.py) 从 `request.state.runtime.pose_calibration` 取得管理器。导入模块或进入页面只读检查。禁止客户端传入关节、文件路径或临时运动轨迹。

| 方法与路径（均在 `/api/calibration` 下） | 用途 |
| --- | --- |
| `GET /state`、`GET /active` | 状态、最近任务、点位与阈值。前者在空闲时额外读取启动条件，后者用于跨页恢复。 |
| `POST /actions` | JSON 的 `action` 支持 `preview_on`、`preview_off`、`auto`、`home`、`stop`。两种运动要求 `confirmed=true` 和当前 HOME 的 `revision`。自动任务可传 `dwell` 秒。停止必须携带匹配的 `job_id`。 |
| `GET /preview/{image}`、`GET /reference/{pose}` | wrist、color、depth 的 JPEG 预览。参考图来自可选的 `VLA_CALIBRATION_REFERENCES/P1.jpg` 至 `P6.jpg`。 |
| `GET /history`、`GET /history/{id}/{pose}/{image}`、`GET /history/{id}/download` | 结束记录、各点图像与整轮 ZIP。历史图像支持额外的 raw 毫米深度 PNG。 |

[任务管理器](../../src/vla_datacenter/runtime/calibration/manager.py) 使用 ResourceManager 的互斥和仅左臂的控制锁，与影子、录像、回放、其他回位、夹爪标定及人工控制互斥。采集台保留原状态枚举，忙时另附 `motion_task`。退出服务时通知线程停止并等待释放。现场适配器使用 MotionControl 原有 50 Hz MIT 控制，禁止 SDK 自动切换，保留 150 ms 反馈与控制周期保护。自动任务用独立的 GripperWorker 定位到标定全闭点与工作开度。不会调用额外夹持行程。

[采集执行器](../../src/vla_datacenter/runtime/calibration/run.py) 在每次持位时保存反馈。稳定窗口结束后取主机新收到的 X3 帧与 Gemini 彩深帧组。按各 CAN 角度包与图像的主机时间差选择最大偏差最小的一组反馈，要求不超过 100 ms。接收时间不表示曝光同步。比较表按 Gemini 对应角度计算。图像编码和文件写入在独立线程进行，期间仍持位。

标定根目录由 `VLA_CALIBRATION_DIR` 指定，默认是录像根目录的同级 `calibrations/`。每轮在独立目录保存 `manifest.json`。每点写完四个图像文件与 `capture.json` 后才替换清单。下载包在 `poses/Pn/` 下保留每点数据，附七轴对比表 `joints_deg.csv`。服务意外退出后残留的运行中记录显示为异常结束，不续跑。独立归位不写采集记录。

本地复验可运行 `python -m pytest test/test_pose_calibration.py`。在仓库根目录运行 `python -m test.calibration_demo <采样包.zip> <演示记录目录> --port 18341` 时只在 127.0.0.1 注册标定接口，使用归档样例与模拟反馈，启动时校对六组首拍角。

## 机械臂配置

[configs/arms.py](../../src/vla_datacenter/configs/arms.py) 用 Python 的 `tomllib` 读取 [left_arm.toml](../../configs/left_arm.toml) 与 [right_arm.toml](../../configs/right_arm.toml)。优先使用 `VLA_CONFIG_DIR`。源码和可编辑安装默认从项目根目录的 `configs/` 加载，wheel 安装后从 Python 安装前缀下的 `share/vla-datacenter/configs/` 加载。配置缺失、通道重复、键名或类型错误会在初始化阶段报错，禁止回退到其他通道。加载配置不会连接硬件。

`get_arms()` 在进程内缓存只读的 `left`、`right` 映射。每个 `ArmConfig` 包含通道、固件版本和计算得到的 SDK 驱动。为保持配置加载独立于 SDK，`sdk_profile_for()` 按官方 `resolve_firmware_profile` 的 NERO 规则映射。小数点后前两位为次版本，其余为补丁号。1.11 对应 `v111`，1.12 到 1.19 对应 `v112`，1.20 对应 `v120`，1.21 及以上对应 `v121`。本项目尚未接入 1.10 及以下固件的 DEFAULT 驱动。

关节反馈和电机参数使用该侧的通道和解析器。采集台观察锁、保存 HOME 时检查空闲、双臂初始化时获取锁也都使用配置中的通道。CLI 可以指定 `--side`，或手动传入 `--channel` 和 `--firmware`。后者使用 SDK 驱动名。双臂控制和单臂保持均通过 `NeroArm.verify_firmware()` 核对实测版本所属驱动，兼容范围内的小版本变化不会触发重新连接。应答缺失、格式异常、固件过旧或驱动不匹配时终止本次操作。

## 双臂与夹爪对象

`arm_manager.left` 和 `arm_manager.right` 各自对应一个 `ArmEndpoint`，保存侧别和配置，不缓存活动连接。关节反馈和参数查询直接使用该侧配置。创建双臂运动任务时，`MotionPair` 复用运行环境注入的机械臂和夹爪管理器。HOME 写入与启动双臂任务均由 `ResourceManager` 核验通道占用。

[create_arm](../../src/vla_datacenter/drivers/arm/factory.py) 每次构造一个尚未连接的 [Arm](../../src/vla_datacenter/drivers/arm/base.py)。单臂初始化、机械臂 CLI 和双臂任务使用相同工厂。`MotionPair` 分别持有左右两个实例，每个实例只使用本侧的配置、控制锁及 SDK 连接。关节指令在同一运动线程中依次发出。[ArmSample](../../src/vla_datacenter/types/arm.py) 保存七轴角度、各组时间戳和运动模式。

启动影子模式且有夹爪配置时，`ShadowController` 通过 `GripperManager` 创建 [GripperPair](../../src/vla_datacenter/runtime/gripper/pair.py)。右臂须实现 [EffectorProvider](../../src/vla_datacenter/drivers/arm/base.py)，由 `create_master_gripper(check)` 创建 [AgxGripper](../../src/vla_datacenter/drivers/gripper/agx.py)。手柄通过 [MasterGripper](../../src/vla_datacenter/drivers/gripper/base.py) 接口读取反馈、设置回弹，借用右臂的 SDK 连接，关闭手柄时保留该连接。

左爪实现 [Gripper](../../src/vla_datacenter/drivers/gripper/base.py) 接口。[GripperWorker](../../src/vla_datacenter/runtime/gripper/worker.py) 独立执行左爪串口读写。影子模式内回位复用已有连接，独立回位只按需打开左爪串口。两种回位都由 [HomeGripper](../../src/vla_datacenter/runtime/gripper/home.py) 在双臂到位后协调左爪张开。

### 通用串口链路

[SerialConfig 和 SerialLink](../../src/vla_datacenter/utils/communication/serial_link.py) 提供字节收发接口。构造配置时校验参数，显式调用 `open()` 或进入 `with SerialLink(config) as link` 时才加载 pySerial 并打开设备。默认使用 1 Mbps、8N1，单次读取和写入超时均为 10 ms，在 POSIX 上请求独占。重复打开会报错，重复关闭无副作用。

`read(size)` 允许短读。`read_exactly(size, deadline)` 接受按 `time.monotonic()` 计算的绝对截止时间，等待锁和分段读取共用同一时限。未读满时抛出 `TimeoutError`，此前已经读取的字节不会放回缓冲区。操作结束后恢复原读取超时。`write(data)` 短写时抛出 `OSError`，不会自动重发。

同一链路的操作共用可重入锁。多个调用方共享连接时，用 `with link.transaction()` 包住完整的请求和应答。见[串口链路测试](../../test/utils/test_serial_link.py)。

### ST3215 夹爪配置

[`load_gripper_config()`](../../src/vla_datacenter/configs/gripper.py) 读取 `VLA_GRIPPER_CONFIG` 指向的普通文件。文件不得为符号链接，大小不超过 16 KiB，须归 root 或当前有效用户所有，组和其他用户不可写。未设置时跳过夹爪，配置校验失败时 `gripper_mode` 为 `invalid`，阻止启动。端口使用 `/dev/serial/by-id/usb-...`，舵机 ID 为 1～253。

- `observe` 允许省略标定，只读取两爪。禁止托管、启动张开、回弹和触发配置。无标定时 `servo_config()` 用 0～4095 格与零限矩构造读取参数，采样层隐藏开度。
- `follow` 保留对外模式名，要求 `manage_follower`、`open_on_start` 均为 `true`，并提供 `calibration`、`master_spring` 和 `trigger`。角度须满足 `master_closed_deg ≤ press_deg < release_deg ≤ rest_deg − 1°`。`trigger.release_delay_s` 指定松开等待秒数，须为非负数，2080 配置和默认值均为 `1.0`。旧版 `squeeze`、`fast_follow`、`grip_on_contact`、`position_enables_torque` 和标定中的 `master_travel_offset_mm` 都会被拒绝。迁移时请按 [2080 配置](../../configs/gripper_2080.json) 更新服务实际读取的文件。
- `GripperConfig.servo_config()` 每次构造独立配置。2080 仓库示例的全闭和机械全开位置为 287 和 1339 格，日常开合的速度上限 `speed=400`、加速度 `acceleration=20`，与配置默认值一致，`calibration.max_torque_pct=20` 转换成限矩原值 200。影子模式、重连和回 HOME 均不会调用 `calibrate()`。

[`ST3215GripperConfig`](../../src/vla_datacenter/configs/st3215gripper.py) 保存全闭和全开的编码器位置（`closed_count`、`open_count`），以及速度上限、加速度和运行限矩的寄存器原值（`speed`、`acceleration`、`torque_limit`）。站点配置将工作张开比例 `target_opening = calibration.target_open_mm / calibration.open_mm` 传给驱动。目标间距须大于零且不超过机械全开间距。

工作张开目标 `target_open_count = round(closed_count + (open_count - closed_count) * target_opening)` 随当前标定动态计算。以 2080 为例，`round(287 + (1339 - 287) * 110 / 178) = 937` 格。更换标定后，预览和运动共用同一个计算结果。配置文件只保留毫米设置和实测端点，不保存推算出的目标格数。

[`ST3215Gripper(port, servo_id, config)`](../../src/vla_datacenter/drivers/gripper/st3215gripper.py) 持有传入的配置对象，构造时不连接设备。`open()` 只打开串口，`ping()` 单独检查通信并向上层传递异常，`close()` 清除状态快照并关闭串口。这三个方法均不写入配置或切换扭矩使能。

调用方在 `open()` 后按需调用 `initialize()`。该方法先读取舵机状态，在位置模式下依次对齐运行限矩、加速度和速度上限，只写入有差异的项。其他模式下会报错并跳过写入。同步过程不改目标位置、使能位和运行模式。速度上限看 `goal_speed`，实测速度 `speed` 随运动变化。

| 设置函数 | 配置字段 | 状态回读字段 | 寄存器原值 |
| --- | --- | --- | --- |
| `set_torque_limit(limit)` | `torque_limit` | `torque` | 0～1000，每格 0.1% |
| `set_acceleration(acceleration)` | `acceleration` | `acceleration` | 0～254 |
| `set_speed(speed)` | `speed` | `goal_speed` | 0～32767 |

每个设置函数写入一次并回读一次。回读一致后更新传入的配置对象，配置文件保持不变。回读不符时保留实测快照并报错，通信失败时清空快照。两种情况都不重发指令。

`read()` 采样一次，按全闭位置和工作张开目标将实测位置线性换算成 `opening`，保存并返回同一个不可变快照。开度限制在 0～1 之间，原始 `position` 保持不变。标定端点重合或舵机处于步进模式时，`opening` 为 `None`。只读属性 `state` 不发起串口通信，首次读取前、读取失败或关闭连接后返回 `None`。

`move(opening)` 接受 0～1 的目标开度，按 `round(closed_count + opening * (target_open_count - closed_count))` 换算为目标位置。`move(1.0)` 对应设定的工作张开距离。开度超出范围或工作行程为零时抛出 `ValueError`。驱动使用最近快照的运行模式，缺少快照时先读一次，再用配置的速度上限和加速度调用 `ST3215Servo.move()`。写入位置可能自动使能，调用方可先用 `initialize()` 同步限矩。

`move()` 只下发一次目标，从下发后的首帧开始统计负载幅值。连续 3 帧 `load > 300`（超过 30%，方向不限）才调用 `disable()`。确认失能后记录触发帧的负载、电流、速度、实测位置和目标位置，返回 `False`。任一帧 `load ≤ 300` 即清零计数，此时若夹爪静止、速度为零且实测位置距目标不超过 3 格，返回 `True`。到位时遇到一两帧超限仍继续回读。若负载持续不超过 30% 且未到位，单独调用 `move()` 会继续等待。

下发目标后立即回读首帧，之后每两次回读之间等待 10 ms。从首帧超限到第 3 帧确认，至少要多等 20 ms，另加两次串口事务和线程调度耗时。通信失败或无法确认失能时直接抛出异常。驱动本身没有运动总超时，返回后没有后台监测。

`grip()` 每次读取 `ST3215GripperConfig.grip_count`，直接下发 `closed_count - 100`，回读一次后返回，不等待到位，不按 `move()` 的 30% 负载阈值失能。夹持指令不修改标定或限矩，`opening` 仍按实测位置和原标定计算。需要观察后续夹持状态时调用 `read()`。

`reset()` 依次调用 `move(1.0)` 和 `initialize()`。张开过程也检查负载，因超载失能时不再补发张开指令。运行时的首次张开单独调用 `initialize()` 后再调用 `move(1.0)`。

`closed_count, open_count = gripper.calibrate()` 在串口打开后显式调用。它会驱动夹爪先闭合再张开，调用前须空爪、整个行程无遮挡。驱动用原标定判断开合方向，支持编码器计数反向的安装。寻端使用实测位置，与 `grip()` 的夹持目标无关。夹持物、机械卡滞和指垫压缩都可能影响读数。

自动标定只在位置模式下运行。每步从实测位置向端点推进最多 16 格，受舵机位置限位和单圈范围约束。速度和加速度原值分别以 100 和 5 为上限，配置为 0 时也使用这两个值。临时限矩取当前运行限矩、配置限矩和 10% 三者中的最小值。每端最多搜索 30 秒。到达软件限位仍未识别端点时，标定失败。

闭合和张开共用 `_seek_endpoint()`。使能和目标回读匹配后，同一步内连续 20 帧 `position` 完全一致即确认端点。变化 1 格就从新位置重新计数，换步、失能或反馈目标不符时清零。两个方向的端点判定均不依赖 `load`、`moving` 或 `speed`。

- **全闭点** 取末帧位置作为 `closed_count`，随后换向。
- **全开点** 取末帧位置作为机械全开点 `open_count`。标定保留完整行程，结束时不发送回退动作。迁移旧配置时须使用实测的机械极限。2080 上次保存的 1239 格已预留 100 格，恢复后的机械极限为 1339 格。新标定直接记录实测值，重复标定不会累计偏移。

换向前先失能。结束时驱动尝试失能并恢复先前的速度、加速度和运行限矩，成功后保持失能。只有恢复回读通过且两个止挡间的机械行程在 700～1400 格内，才更新内存配置和当前快照的开度，并返回两个端点。失败会抛出异常，原标定保留。驱动不写配置文件或 EEPROM，是否保存由上层决定。见[自动标定离线测试](../../test/gripper/test_st3215_calibration.py)。

`enable()` 和 `disable()` 各写一次扭矩开关，随后通过 `read()` 更新快照并确认 `enabled`。首次回读不符时，等待 3 ms 再读一次，仍不符则抛出 `RuntimeError` 并保留最后一次实测快照。读写通信失败时清空快照并向上传递异常，不重发指令。使能沿用舵机已有的目标位置和限矩，调用方需在使能前核对这两项。失能后串口保持连接。

[左爪驱动探测脚本](../../test/gripper/probe_st3215_gripper.py) 复用站点配置的 `servo_config()`。`observe` 只允许 `read`，无标定时隐藏开度。托管模式下，`enable` 和 `disable` 只切换扭矩开关，允许目标与实测位置不同。`move-closed` 打开连接后直接调用一次 `ST3215Gripper.grip()`，打印即时回读后关闭连接。它沿用当前运行限矩，跳过初始化和卸力。见[现场操作说明](../../test/README.md#st3215-左爪驱动检查)。

### ST3215 速度校正

`ST3215Gripper.calibrate_speed(distance_mm, *, target_close_s)` 由设置页单独触发。站点传入 `calibration.target_open_mm` 和 `target_close_s`，分别为工作间距和目标闭合耗时（默认 1 秒）。驱动按当前标定换算张开目标，沿用普通张开的到位条件和连续 3 帧超载保护。

张开到位后，用单调时钟从下发 `grip_count` 开始计时。夹紧时持续回读，首次收到 `load >= 200` 且 `position <= closed_count + 3` 的反馈即结束计时。这里使用 `PRESENT_LOAD` 幅值作为夹紧判据，`torque` 是运行限矩的设定值，运动前就可等于 200。提前达到负载阈值、单程超过 12 秒或收到停止请求时，驱动尝试失能并中止校正。

确认失能后按 `round(old_speed * elapsed_s / target_close_s)` 计算新速度上限，写入 RAM 并回读。结果须在 1～32767 内。加速度沿用配置值，全程只测一次，不追加验证动作。以 110 mm 的行程为例，目标耗时为 1 秒，若原速度为 400，实测耗时为 0.60 秒，校正值为 240。行程只用于定位和显示实测平均速度，调整工作间距后仍按目标耗时计算。加减速和夹紧过程会影响实际耗时，比例换算只能估计新设定。见[驱动计时测试](../../test/gripper/test_st3215_speed.py)和[速度校正全流程测试](../../test/gripper/test_speed_calibration_pipeline.py)。

### 左夹爪标定接口

[标定路由](../../src/vla_datacenter/api/gripper.py) 通过 `GripperManager.calibration` 访问[后台任务](../../src/vla_datacenter/runtime/gripper/calibration.py)。下表路径均以 `/api/gripper/calibration` 为前缀。所有写请求均接受同源 JSON，响应包含最新状态。

| 请求 | 请求体 | 行为 |
| --- | --- | --- |
| GET | 无 | 仅查询配置与任务状态，不打开串口 |
| POST `/start` | `{"confirmed":true}` | 202，独占左爪串口执行寻端 |
| POST `/speed` | `{"confirmed":true}` | 202，独占左爪串口测量闭合时间并自动保存速度 |
| POST `/cancel` | `{"job_id":"…"}` | 202，请求停止，继续轮询至结束 |
| POST `/save` | `{"job_id":"…"}` | 200，只写当前任务在服务端产生的结果 |
| POST `/discard` | `{"job_id":"…"}` | 200，丢弃预览，不访问设备或改写配置 |

行程标定（`kind=position`）按 `idle → starting → closing → opening → ready → saved` 变化。放弃后回到 `idle`，中止或失败分别为 `cancelled`、`failed`。`current` 和 `result` 分别表示现场值和待确认值，含机械端点 `closed_count`、`open_count`、最大指尖间距 `open_mm`、工作张开间距 `target_open_mm`、对应的编码器目标 `target_open_count`、夹持目标 `grip_count` 和零点偏移 `offset_raw`。响应另含 `servo_id`、`job_id`、`error` 和 `blocked_reason`。未确认操作、任务冲突或旧任务编号返回 409，手动保存失败返回 503。每个运行实例只保留一个预览，刷新页面不影响任务。

速度校正（`kind=speed`）与行程标定共用任务和停止接口。有待处理的行程预览时不能启动。查询返回当前 `speed`、`target_close_s` 和 `speed_blocked_reason`。校正流程为 `starting → opening → closing → saved`，取消或失败分别进入 `cancelled` 或 `failed`。成功后 `speed_result` 返回 `distance_mm`、`elapsed_s`、`measured_mm_s`、`end_load`、`old_speed` 和 `new_speed`，同时写入程序日志。页面结果保留至下次启动标定或服务重启。

启动和保存与双臂任务、单臂人工控制和录制互斥。寻端前检查型号、ID、故障、模式和电压，允许重装导致旧标定失效。恢复参数并确认失能后，复核零点在标定过程中未改变，且舵机限位覆盖夹持目标与两个端点。取消与服务退出均通知驱动停止寻端，待失能、恢复和关闭串口后释放占用。清理失败时报告错误。

保存时核对配置路径及内容版本，在原目录加锁，校验并原子替换 `VLA_GRIPPER_CONFIG` 指向的文件。行程标定仅更新 `calibration.closed_count`、`calibration.open_count` 和 `calibration.offset_raw`。速度校正仅更新顶层 `speed`，写回配置失败时尝试在已失能的舵机上恢复旧速度。两种操作均保留原文件权限及其他字段，不写 EEPROM。见[接口测试](../../test/interfaces/test_gripper_calibration_api.py)和[内存串口全流程测试](../../test/gripper/test_calibration_pipeline.py)。

### ST3215 寄存器

[Register、ServoMode、TorqueSwitch 和 EEPROMLock](../../src/vla_datacenter/types/st3215.py) 分别定义寄存器起始地址、运行模式、扭矩开关值和 EEPROM 写入锁标志。`Register` 按[飞特 STS 内存表](https://ftservo.github.io/ftservo-wiki/reference/parameter/memory-sts/)标明各区权限和字段长度。例如 `protocol.read_registers(servo_id, Register.PRESENT_POSITION, 2)` 读取地址 56～57 的两个小端字节。

[ST3215Servo](../../src/vla_datacenter/drivers/gripper/st3215servo.py) 的 `enable()` 和 `disable()` 向 `Register.TORQUE_ENABLE`（地址 40）写入一个字节，分别为 `TorqueSwitch.ENABLE`（1）和 `TorqueSwitch.DISABLE`（0）。读取状态时使用同一枚举解释使能位。

`set_mode(mode)` 只向 `Register.MODE`（地址 33）写入一个字节，支持位置伺服、恒速电机、PWM 开环和步进四种模式。调用方负责管理使能和 EEPROM 锁，可通过 `read().mode` 确认当前模式。

`unlock_eeprom()` 向 `Register.EEPROM_LOCK`（地址 55）写入 0，允许后续 EEPROM 配置掉电保存。`lock_eeprom()` 写入 1，后续 EEPROM 配置只在本次上电期间生效。两个方法都只写锁标志。

`ST3215Servo.read()` 每次返回新的 `ServoState` 快照。上层驱动负责保存和刷新状态，切换模式或设备重启后需重新读取。调用 `move(position, speed, acceleration, mode=state.mode)` 时必须显式传入当前模式。`ST3215Servo` 不缓存反馈，`move()` 也不读取或切换模式。

位置伺服模式下，`move()` 一次写入地址 41～47，依次为加速度、目标位置、零值 PWM 和速度上限。恒速、PWM 和步进模式抛出 `NotImplementedError`，不写运动寄存器。见[舵机驱动离线测试](../../test/gripper/test_st3215_servo.py)。

[ServoState](../../src/vla_datacenter/drivers/gripper/base.py) 保存一次采样的不可变快照。写入目标 `goal`、实测位置 `position` 和内部反馈目标 `feedback_goal` 分别来自地址 42、56 和 67。快照也保留型号、总线 ID、运行模式、加速度、PWM 和速度设定、异步写标志及故障位掩码。跟随与回 HOME 通过 `GripperWorker` 共用 `ST3215Gripper` 的状态和动作接口。

### ST3215 串口协议

[ST3215Protocol](../../src/vla_datacenter/utils/protocol/st3215_protocol.py) 使用已打开的 `SerialLink`。协议层提供单播 `ping(servo_id)`、`read_registers(servo_id, address, size)` 和 `write_registers(servo_id, address, data)`。读操作返回原始字节，查询和写操作收到有效应答后返回 `None`。写操作要求寄存器 8 的应答级别为 1，写应答仅表示通信成功。地址范围按字节计算，每次最多读 253 字节或写 252 字节。

每次收发共用一把事务锁。协议先检查残留输入，再调用可选的 `before_write`。请求写完后开始计时，回显与应答共用默认 10 ms 的接收时限，分次读取不会重新计时。只有完整匹配请求的回显才会被剥离。帧头、ID、长度、校验和或状态码异常时抛出 `RuntimeError`，未读满时抛出 `TimeoutError`。失败不重发。见[固定帧测试](../../test/utils/test_st3215_protocol.py)。

[只读测试](../../test/utils/probe_st3215_read.py)和[扭矩开关测试](../../test/utils/probe_st3215_torque.py)直接调用协议，独立于现有夹爪驱动。两者只在带 `--execute` 运行时连接设备，使用 `VLA_GRIPPER_CONFIG` 中的端口和 ID。扭矩开关测试只写 RAM 40，随后读取三次，以最后两次核实结果。操作步骤见[现场测试说明](../../test/README.md#st3215-左爪协议检查)。

## 设备与相机

[open_devices](../../src/vla_datacenter/runtime/devices.py) 顺序调用驱动的 `open()`，所有设备就绪后才执行任务。任务结束或出错时按相反顺序关闭。连接失败的驱动负责清理自己的部分资源。

[CameraFactory](../../src/vla_datacenter/inputs/cameras/factory.py) 按字符串类型注册构造器。注册和创建实例不连接设备。可用 `functools.partial` 绑定不同机型的连接选项。调用端只需要 [Camera](../../src/vla_datacenter/inputs/cameras/base.py) 的 `open()`、`read(timeout_s)` 和 `close()`。

```python
from vla_datacenter.inputs.cameras import CameraFactory
from vla_datacenter.runtime.devices import open_devices


def read_once(kind, builders):
    factory = CameraFactory()
    for name, build in builders.items():
        factory.register(name, build)
    camera = factory.create(kind)
    with open_devices(camera):
        return camera.read(timeout_s=0.5)
```

超时返回 `None`，故障抛出异常。[CameraFrame](../../src/vla_datacenter/types/frames.py) 保存主机接收的 Unix 纳秒时间戳和至少一路 `StreamFrame`。每路包含唯一名称、编码、不可变字节和可选设备时间戳。不同设备的时钟原点可能不同。单路视频和同步彩色、深度帧组使用同一接口。[相机工厂测试](../../test/cameras/test_camera_factory.py) 提供可运行示例，未预注册真实 X3 或 Gemini 驱动。

## NERO 通信与控制

### 临时 SocketCAN 事务

[CANLink.open()](../../src/vla_datacenter/utils/communication/can_link.py) 按通道和标准帧 ID 列表打开独立套接字，退出上下文时关闭。关节状态和快照默认只收帧，参数查询与人工模式切换显式传入 `writable=True`。链路保留原始帧供事务检查。`is_standard_frame()` 核对经典 CAN 数据帧、DLC 和载荷长度。

[NeroProtocol](../../src/vla_datacenter/utils/protocol/nero_protocol.py) 按 `sdk_profile` 为每次采样创建独立的 pyAgxArm 解析器，负责反馈解码、固定参数查询和模式报文编解码。这条路径不创建 SDK 控制实例。`v120` 与 `v121` 继承 `v112` 的解析器，缺少指定驱动时直接报错。

### SDK 控制连接

[NeroArm](../../src/vla_datacenter/drivers/arm/nero/driver.py) 通过 [NeroSDKAdapter](../../src/vla_datacenter/drivers/arm/nero/sdk.py) 使用 pyAgxArm。常规连接关闭并回读 SDK 自动切换开关，发送保护 `_GuardedSender` 拦截模式帧 `0x151`。首次发送失败后，该连接拒绝后续帧，即使 SDK 已清除通信错误也会保留失败状态。

[控制状态校验](../../src/vla_datacenter/drivers/arm/nero/state.py) 检查控制器状态、四组角度和七轴低速反馈，避免 SDK 用零补齐缺失角度。过期、故障或越界均抛出 `ArmNotReady`。[关节限位](../../src/vla_datacenter/drivers/arm/nero/limits.py) 取 [现场配置](../../src/vla_datacenter/types/nero.py) 和 SDK 范围的交集。

| 方法 | 返回值 | 反馈未收齐时 |
| --- | --- | --- |
| `poll_state()`、`read()` | `ArmState`，含控制来源、到位标志、逐轴使能位和 `ArmSample`，允许关节未使能 | 前者返回 `None`，后者抛出 `ArmNotReady` |
| `poll()`、`sample()` | `ArmSample`，额外检查 CAN 来源、七轴使能及运动到位条件 | 前者返回 `None`，后者抛出 `ArmNotReady` |

`enable()` 和 `disable()` 在核验控制锁后，每次调用只发一帧七轴 `0x471` 报文。`joint_index=8`，使能和失能的 `enable_flag` 分别为 `0x02` 和 `0x01`。调用不切换模式、不发位置目标、不等待或自动读取反馈。**调用方须等新反馈到达，再通过 `arm.read().enabled` 核实七轴实际使能位。** `read()` 读取 SDK 当前缓存，紧接发送调用时可能仍读到上一帧。两者仅作为驱动接口提供，网页、HTTP 和 CLI 均未增加独立的使能或失能操作。

`move_mit(target, check=...)` 接受七轴弧度目标、刚度、阻尼和逐轴前馈力矩。驱动检查目标和参数，SDK 适配器按 J1 至 J7 顺序调用官方单轴接口，每轴发送前调用运行层传入的 `check()`。持位、回 HOME 与影子跟随的循环和退出条件由运行层管理。

## 关节状态读取

`GET /api/arms/{side}/joints` 只接受 `left` 和 `right`，2080 配置中分别对应 `can_nero_left`、`can_nero_right`。路径不接受原始通道名。同步路由使用 FastAPI 工作线程，调用 [runtime/arm/feedback.py](../../src/vla_datacenter/runtime/arm/feedback.py) 组合单臂快照。每次查询独立读取，无常驻采集线程或历史值回填。

[被动反馈驱动](../../src/vla_datacenter/drivers/arm/nero/feedback.py) 过滤本机发送回环、非标准帧、错误帧、远程帧、长度异常和超时帧。四组角度帧为 `0x2A5/6/7/9`，控制器状态为 `0x2A1`，电机高速反馈为 `0x251–257`，驱动低速反馈为 `0x261–267`。每次接收总预算 150 ms，角度齐全后最多再等 40 ms 收集低频状态。套接字在返回前关闭。

同一接收窗口还收集法兰反馈 `0x2A2`（X、Y）、`0x2A3`（Z、Rx）和 `0x2A4`（Ry、Rz）。SDK 将位置从微米换算为米，角度从千分之一度换算为弧度。三帧均有效且未超过 150 ms 后按 SDK 的 `get_flange_pose` 顺序组装，调用 `Validator.is_pose6` 检查角度范围。任一帧缺失、过期或姿态校验失败时，两个位姿字段同时为 `null`，不影响关节角度的可用性。

| 响应字段 | 含义 |
| --- | --- |
| `side`、`channel` | 所选侧和服务器 CAN 通道 |
| `timestamp`、`age_ms` | 四组角度中最早的主机接收时间（Unix 秒），以及采样时该组的年龄（毫秒），不含浏览器和隧道延迟 |
| `joints` | 七项，按 `index` 1 至 7 排序。每项包含 `position_rad`、`velocity_rad_s`、电流估算的 `torque_nm` 和布尔值 `enabled` |
| `joints[].bus_voltage_v`、`driver_temp_c`、`motor_temp_c` | 低速帧中的母线电压（V）、驱动器温度与电机温度（°C） |
| `joints[].bus_current_ma`、`motor_current_ma` | 低速帧的无符号母线电流与高速帧的有符号电机电流。SDK 解码值以 A 表示，接口分别换算为整数 mA |
| `joints[].flags` | 低速帧的七个布尔诊断标志。该帧缺失时整个对象为 `null` |
| `position_m` | 法兰在基座坐标系中的位置 `[X, Y, Z]`（米），未应用工具偏移 |
| `orientation_rad` | 法兰姿态 `[Rx, Ry, Rz]`（roll、pitch、yaw，弧度），固定轴 XYZ 旋转，矩阵为 `Rz · Ry · Rx` |
| `control_mode`、`mode_feedback`、`arm_status`、`motion_status`、`teach_status`、`error_code` | SDK 控制模式、运动模式、机械臂状态、运动状态、示教状态枚举名及整数故障码 |
| `lock_held`、`lock_pid` | 按锁文件设备号和 inode 查询 Linux `/proc/locks`，不读取残留 PID、不创建或试拿锁。无法确认时为 `null` |

每轴低速帧的状态字节由 SDK 解码。位 0 至 5 依次对应 `flags.voltage_low`、`motor_overheat`、`overcurrent`、`driver_overheat`、`collision` 和 `driver_error`，位 6 仍单独返回 `enabled`，位 7 对应 `flags.stall`。高速帧和低速帧各自判断时效，任一帧缺失不影响另一帧。

无效侧别返回 422。缺少 SDK、通道不可用、角度不齐或任一必需帧超过 150 ms 时返回 503 和 `detail`，其余缺失的反馈字段为 `null`。快照及不可用响应使用 `Cache-Control: no-store`。请求不会调用 CLI 控制路径。

## 手动查询电机参数

`POST /api/arms/{side}/parameters` 与关节反馈共用左右臂映射，不接受查询参数、请求体或跨源浏览器调用。[运行层](../../src/vla_datacenter/runtime/arm/parameters.py) 在单个服务进程内按臂限制并发和频率。每臂同一时间最多一轮，两次开始至少间隔 1 秒。重复请求直接返回 429，不排队。这里的互斥仅用于参数读取，不涉及 CAN 控制权文件锁。

[电机参数驱动](../../src/vla_datacenter/drivers/arm/nero/parameters.py) 通过临时 SocketCAN 套接字按顺序发出最多 16 帧。仅允许 NERO SDK 的两种查询。

- `0x472` 逐轴查询角度与速度上限、加速度上限，按关节索引匹配 `0x473` 和 `0x47C`。
- `0x477` 查询法兰参数及碰撞等级，匹配 `0x478` 和 `0x47B`。设置、周期反馈和负载使能均关闭，载荷与 SDK 默认查询逐字节比对测试。

收发共用 1 秒预算，不自动重发。仅解析已经发出对应查询之后收到的有效应答。返回 `side`、`channel`、`timestamp`（最后有效应答的 Unix 秒）、`joints`（按 J1 至 J7 排列）和 `flange`。缺失的量单独返回 `null`，没有有效应答或通道不可用时返回 503。响应禁用缓存。

| 字段 | 含义和单位 |
| --- | --- |
| `joints[].min_angle_deg`、`max_angle_deg` | 最小、最大角度（°） |
| `joints[].max_velocity_rad_s`、`max_acceleration_rad_s2` | 最大角速度（rad/s）与最大角加速度（rad/s²） |
| `joints[].collision_level` | 关节碰撞保护等级 |
| `flange.linear_velocity_m_s`、`linear_acceleration_m_s2` | 末端线速度（m/s）与线加速度（m/s²）上限 |
| `flange.angular_velocity_rad_s`、`angular_acceleration_rad_s2` | 末端角速度（rad/s）与角加速度（rad/s²）上限 |

## 协作锁与进程检查

`ResourceManager.command()` 对同一运行环境中的操作请求实行非阻塞互斥。忙时立即拒绝，不排队执行。HTTP 请求返回后，运动任务和录制会话仍各自保留占用记录。单臂初始化或切换模式等待设备应答期间，页面可以继续轮询状态。

[control_session](../../src/vla_datacenter/utils/control_lock.py) 管理一次控制会话，`observe_control_lock()` 只读观察锁表。单臂初始化、人工模式切换、`arm check`、`arm hold` 和左臂 MIT 诊断只锁定所选通道。独立回 HOME、启动影子模式各建立一次双臂会话。

1. 拒绝空通道列表和重复通道。按通道名排序，依次取得所有非阻塞 `flock` 写锁。默认目录为 `/tmp/stellar_locks`，可通过 `STELLAR_LOCK_DIR` 指定。锁文件名和持有者字段与 UMI 的 `oversea/hw_lock.py` 兼容。
2. 全部锁取得后、首次打开驱动前，调用一次 `check_old_controllers()` 排查已知的旧控制程序，再核验每个锁。锁忙、发现冲突或检查失败时，`ExitStack` 逆序释放已取得的锁。不会终止其他进程或删除锁文件。
3. 运行期间不启动进程扫描线程。`ControlLease.verify()` 复用 `/proc/self/fdinfo` 句柄，每次用 `pread` 读取当前内核锁记录，核对 PID、独占写锁、路径及文件身份。逐轴发送前仍要验证双锁。控制结束先断开驱动，再释放锁。未使用协作锁的程序仍可独立写入 CAN，启动后新出现的旧控制程序不会被自动发现。

## 单臂上电初始化

[初始化接口](../../src/vla_datacenter/api/arm_mode.py) 使用同源 JSON `POST /api/arms/{side}/initialize`。路径只接受 `left` 和 `right`，禁止查询参数。请求体严格限定为 `{"confirmed":true,"enable_hold_confirmed":true}`，要求操作员确认原任务已终止、现场已支撑并允许使能和原位保持。缺少确认、任一字段不为布尔值 `true` 或带有多余字段时返回 422。旧版复位请求不能授权初始化。

路由通过 `Depends(get_arm_manager)` 取得 [ArmManager](../../src/vla_datacenter/runtime/arm/manager.py)，调用 `initialize_arm(side, body)`。[ResourceManager.manual_arm()](../../src/vla_datacenter/runtime/resources.py) 保证初始化与人工模式切换、运动和采集动作互斥，忙时直接拒绝。

[initialize_arm(endpoint)](../../src/vla_datacenter/runtime/arm/initialization.py) 取得所选通道的锁并创建驱动，用 `open(lease=lease, manual_mode=False)` 允许该连接显式切换模式。随后调用同文件的 `initialize(arm, expected_version, side=endpoint.side)`。流程依赖 [InitializableArm](../../src/vla_datacenter/drivers/arm/base.py) 接口，`prepare_initialization()` 将控制锁核验挂到每次发送前。服务启动和普通任务都不会调用此流程。

1. **等待反馈。** 关闭 SDK 自动模式切换并回读确认，最多等待 3 秒。仅 `v111` 在 300 ms 后仍无状态帧、四组关节角和七轴驱动反馈时，调用一次 `set_normal_mode()` 尝试恢复推流。已有部分反馈或其他版本只等候完整反馈。
2. **核验设备。** `arm.poll_state()` 检查反馈时效（150 ms）、控制器状态、示教、错误码、角度限位和驱动标志。初始化允许待机、CAN 或 WEB 来源，运动模式限 MOVE_P、MOVE_J 和 MOVE_MIT。MOVE_J 未到位也可进入初始化。实测固件版本必须与所选臂配置完全一致。
3. **清错与使能。** `_wait_update()` 在 `arm.clear_error()` 前后分别等到七轴反馈全部更新。若仍有未使能关节，调用一次 `arm.enable()`，再由运行层在 3 秒内确认七轴使能。已报告的急停和故障会在清错前中止流程。
   - 左臂收到每个阶段所需的新反馈后即继续，跳过 300 ms 静止观察、关节角偏移和高速帧速度检查。允许 MOVE_J 和 MOVE_MIT 之间的反馈变化。
   - 右臂及未指定侧别的初始化仍在每段连续观察至少 300 ms。各轴相对起点的偏移不得超过 0.2°，有电机高速帧时还要求速度绝对值不超过 0.02 rad/s。
4. **切换与持位。** 固定最近一次七轴实测角度。若尚未处于 CAN 和 MOVE_MIT，显式请求一次 MIT，随即在同一周期发送首轮七轴目标。开始持位后 150 ms 内须收到晚于首轮发送完成时间的新 CAN 控制状态。首轮确认与后续持位均允许左臂反馈 MOVE_J 或 MOVE_MIT，包括 MOVE_J 未到位。右臂仍要求 MOVE_MIT。目标频率 50 Hz，持位约 1 秒。失锁、丢帧、失能、模式异常、控制周期超过 150 ms 或偏移超过 5° 都会终止持位。

运行层在返回前核验锁，成功和异常退出都先关闭连接再释放锁。接口从持位末帧 `ArmSample` 读取 `mode_feedback`。例如左臂持续反馈 MOVE_J 时，完成持位后 HTTP 200 返回 `{"side":"left","initialized":true,"control_mode":"CAN_CTRL","mode_feedback":"MOVE_J"}`。任务或锁冲突、驱动拒绝操作返回 409，通信异常等导致结果无法确认时返回 503。**结束后停止发送目标，不保证继续持位。** 失败或超时也可能已使能或切换模式。程序不主动失能、不回切、不执行断力复位。客户端不会自动重试。请保持可靠支撑并重新读取设备反馈。

## 人工模式切换与启动检查

关节 GET 保留 `control_mode` 和 `mode_feedback` 的 SDK 枚举。`startup_issue`、`home_issue` 和 `mode_issue` 分别表示常规启动、独立回 HOME、人工切换模式的阻塞原因，无阻塞时为 null。三者基于同一个被动快照，不包含任务互斥、控制锁、固件查询或双臂对位。采集动作在提交时重新读取两臂并检查锁。条件冲突返回 409，无需启动运动线程。启动检查和持锁后的运动循环共用 `motion_mode_issue()`。两臂必须保持 CAN 控制，左臂允许 MOVE_J 或 MOVE_MIT，右臂仅允许 MOVE_MIT。开始影子时再次核对七轴差。

[人工切换接口](../../src/vla_datacenter/api/arm_mode.py) 使用同源 JSON `POST /api/arms/{side}/mode`。仅允许以下六个字段，路径侧别限 left、right。

| 字段 | 取值 |
| --- | --- |
| `expected_control_mode`、`control_mode` | 确认前和目标来源。CAN_CTRL 或 ETHERNET_CONTROL_MODE |
| `expected_mode_feedback`、`mode_feedback` | 确认前和目标运动模式。MOVE_J 或 MOVE_MIT |
| `speed_percent` | 1 到 100 的整数，随组合模式帧写入 |
| `confirmed` | 必须为布尔值 true |

[运行流程](../../src/vla_datacenter/runtime/arm/mode.py) 与采集动作互斥，忙时直接拒绝。只取得所选臂的锁。检查原模式、示教、使能、驱动、反馈时效和限位。固件查询后再次核对锁及静止状态，连续观察至少 200 ms，七轴速度绝对值不超过 0.02 rad/s，偏移不超过 0.5°。MOVE_J 的到位标志不参与人工切换判断。

[单次驱动请求](../../src/vla_datacenter/drivers/arm/nero/mode.py) 仅支持配置与实测一致的 1.11、1.23。使用 SDK 编码，严格核对一次固件查询及一次组合模式请求。发出后 150 ms 内至少三帧新状态匹配，持续至少 40 ms，连续反馈间隔及末帧年龄不得超过 50 ms。回退或异常均拒绝确认。200 仅返回已确认的 `control_mode`、`mode_feedback`，速度比例无法从该帧读回。失败后不能推定原模式未变，不重发、不回切。

## NERO 命令行控制流程

指定 `--side` 时，CLI 通过 `Runtime` 的 `arm_manager` 使用对应的左右臂配置。指定 `--channel` 和 `--firmware` 时，CLI 直接将通道与驱动版本交给[单臂流程](../../src/vla_datacenter/runtime/arm/endpoint.py)。每条命令独立创建 [NeroArm](../../src/vla_datacenter/drivers/arm/nero/driver.py)。两侧共用 [requirements-arm.txt](../../requirements-arm.txt) 固定的官方 pyAgxArm，各自实例化对应驱动。SDK 与 Linux SocketCAN 只在显式使用设备时需要。

1. `arm check` 和 `arm hold` 由 `NeroArm.open()` 建立控制会话。单臂初始化、双臂任务和左臂 MIT 诊断传入已持有的 `ControlLease`，驱动核验通道和持锁状态后复用，避免重复加锁和扫描。
2. `arm check` 在 [hold.py](../../src/vla_datacenter/runtime/arm/hold.py) 中调用 `stationary_sample(arm)`，通过 `arm.poll()` 检查控制状态和四组角度时间戳是否更新，返回静止姿态，不发送运动目标。
3. `arm hold --execute` 调用同模块的 `hold_current(arm, duration_s)`。固件核对通过后重新做静止采样，要求该臂已处于 CAN 和 MIT。冻结当时的七轴弧度值，以 50 Hz 为目标调用 `arm.move_mit()`，按顺序发送 `0x15A–0x160`，使用 `kp=10`、`kd=0.8`、`v_des=0`、`t_ff=0`。保持目标不随实测角度漂移。
4. 每轴发送前核验控制锁，首轮七轴发完后须收到更新的 MOVE_MIT 状态帧。失锁、故障、丢帧、偏差超限或退出 MIT 时终止发送。正常和异常退出均断开连接并释放锁，不自动清错、使能、失能、回 HOME 或操作夹爪。

初始检查采用 2 秒等待上限、150 ms 反馈时效、200 ms 静止观察和 0.5° 变化上限。保持时间默认 1 秒，最短 0.2 秒，要求在启动后约 150 ms 内确认模式，保持时偏离目标超过 5° 会报错。这些是当前实现的检查参数，尚未经过真机标定。Python 循环不提供硬实时保证。参考 [NERO 驱动文档](https://github.com/agilexrobotics/pyAgxArm/blob/master/docs/nero/nero_api.md#single-joint-mit-control--move_mit)。

### 左臂显式 MIT 请求诊断

[独立入口](../../test/probe_left_mit.py) 调用 [probe_left_mit()](../../src/vla_datacenter/runtime/arm/mode.py)，为左臂单独创建 [NeroMITProbe](../../src/vla_datacenter/drivers/arm/nero/diagnostics.py)，并传入 `stationary_sample` 做静止检查。持锁连接后只允许一次 `0x4AF` 固件查询与一次 `0x151` 模式请求。每次发送前复核持锁状态。实测固件必须和配置一致，七轴已使能且静止，起始模式须为 `MOVE_J`。诊断驱动关闭并回读 SDK 自动模式开关，经 `select_mit()` 调用一次 `set_motion_mode("mit")`。退出时断开并释放锁，不切回、不重试。

TX 内容来自 SDK 编码后提交给本机总线的帧。RX 来自同一连接的 SDK 回调，仅统计发送完成后 150 ms 内时间戳有效的标准 `0x2A1` 数据帧。模式字节为 `0x06` 表示控制器上报 MIT，不能证明特定电机已接收透传目标。

CLI 成功返回 0，运行失败返回 1，参数错误返回 2，协作锁忙返回 3，键盘中断返回 130。锁只协调使用同一锁文件的程序，不能替代控制器的状态反馈或阻止独立的 CAN 写入。

## HTTP 与验证

| HTTP 接口           | 成功响应                            |
| ------------------- | ----------------------------------- |
| `GET /health`       | HTTP 200，JSON 为 `{"status":"ok"}` |
| `GET /api/arms/{side}/joints` | HTTP 200，单臂七轴关节及末端法兰位姿快照 |
| `POST /api/arms/{side}/initialize` | HTTP 200，单臂已完成初始化及短时原位保持 |
| `POST /api/arms/{side}/mode` | HTTP 200，已确认的控制来源与运动模式 |
| `POST /api/arms/{side}/parameters` | HTTP 200，单臂关节限制、碰撞等级与法兰参数 |
| `GET /docs`         | Swagger UI 交互文档                 |
| `GET /openapi.json` | FastAPI 生成的 OpenAPI 描述         |

[离线测试](../../test/) 使用模拟驱动或内存 CAN，覆盖以下路径。

- 通信与解析覆盖 [CAN 链路](../../test/utils/test_can_link.py)、[NERO 协议](../../test/utils/test_nero_protocol.py)、[模式请求](../../test/arm/test_arm_mode.py)、[参数查询](../../test/arm/test_parameter_driver.py)与[双臂快照](../../test/arm/test_snapshot.py)。
- 控制连接覆盖 [协作锁](../../test/arm/test_arm_control.py)、[单帧使能和失能、独立回读](../../test/arm/test_nero_power.py)、[虚拟 CAN 报文](../../test/arm/test_nero_virtual.py)与[独立 MIT 诊断](../../test/arm/test_mit_probe.py)。
- 运行流程覆盖 [单臂初始化](../../test/arm/test_arm_bringup.py)、[原位保持](../../test/arm/test_arm_hold.py)、[初始化与采集互斥](../../test/runtime/test_collection.py)及 [HOME 配置](../../test/interfaces/test_home_api.py)。

## 数据管理 API

[数据管理路由](../../src/vla_datacenter/api/data.py) 通过 `DataDep` 使用当前进程的 `Runtime.data_manager`。录制与管理通过 [recordings_dir()](../../src/vla_datacenter/configs/data.py) 读取 `VLA_DATA_DIR`，默认目录为 `~/.local/share/vla-datacenter/recordings`。读取列表不创建目录，也不打开设备。

| 接口 | 请求与响应 |
| --- | --- |
| `GET /api/recordings` | 返回 `recordings` 和 `disk`，空间单位为字节 |
| `GET /api/recordings/{session_id}` | 返回单条 [RecordingInfo](../../src/vla_datacenter/types/data.py) |
| `PUT /api/recordings/{session_id}/product` | 提交 `{"product":{"id":"P001","name":"午餐肉"}}` 或 `{"product":null}`，返回更新后的 RecordingInfo |
| `GET /api/recordings/{session_id}/playback` | 返回会话编号 `session_id`、时长 `duration_ms` 和按采样时间排列的 `frames` |
| `GET /api/recordings/{session_id}/frames/{camera}/{stamp}` | 读取 wrist、gemini 或 depth 的单帧，返回 `image/jpeg` |
| `GET /api/recordings/{session_id}/download` | 返回以会话编号命名的 ZIP |
| `POST /api/recordings/download` | JSON 提交 `session_ids`，返回包含所选会话的 ZIP |
| `DELETE /api/recordings/{session_id}` | JSON 提交 `{"confirmed":true}`，返回 `deleted` 编号列表 |
| `POST /api/recordings/delete` | JSON 提交 `session_ids` 和 `confirmed: true`，返回 `deleted` 编号列表 |

列表从清单取得 `started_ns`、`ended_ns`、`samples` 和错误原因，用起止时间计算 `duration_s`。当前会话优先采用 `CollectionManager.status()` 中的进度和 `closing` 标志，区分 `recording` 和 `saving`。已结束的 `complete`、`incomplete` 可以操作，其他异常显示为 `abnormal`。页面按 `can_download`、`can_delete` 和 `can_edit_product` 展示操作，服务端执行前独立复核。

单条详情和标签更新的响应通过 `config` 返回已有的 `target_hz`、`units.joints`、`units.depth` 与 `home.current` 中的名称、标签和两组角度。响应将当前点放在 `config.home`，省略历史版本。列表和没有配置的记录返回 `config: null`。数据管理复用读取到的清单，不额外查询设备。

列表与详情的 `product` 返回商品编号和名称，旧记录或未设置时为 null。编辑标签与删除、下载、其他编辑互斥。存储层在会话目录内先写临时文件，刷盘后原子替换 `manifest.json`，保留清单中的其他字段。清除时移除 `product` 键。

[回放时间轴](../../src/vla_datacenter/runtime/data/playback.py) 读取 `samples.jsonl`，从首个有效画面开始按 `time_ns` 计算 `at_ms`。每项含 `wrist`、`gemini`、`depth`，取对应归档文件名的 1 至 19 位十进制纳秒字符串，避免 JavaScript 整数精度损失。缺失镜头为 null，非法路径不进入时间轴。跳过损坏行、非递增时间和连续重复画面，时长按最后采样时间加末次间隔计算。无有效画面时返回空数组和零时长。单帧读取只校验会话清单和目标文件，固定按镜头与时间戳定位图像，深度 PNG 通过 `depth_preview` 转为伪彩 JPEG。每次读取都独立完成，无需保持连接或长期占用控制锁。

请求仅接受录制器生成的 `YYYYMMDDTHHMMSSZ-十位十六进制` 编号。批量操作先占用所选会话，逐一校验目录安全性、清单归属和完成状态。任一预检不通过则整批拒绝。删除过程中若磁盘出错，已删除的文件无法回滚，需要刷新核对。操作占用记录只在当前服务进程内共享，多个下载可以并行，删除和编辑标签需要独占所选会话。运动与录制锁不参与文件传输。

[Storage](../../src/vla_datacenter/utils/storage/storage.py) 负责磁盘访问，通过目录描述符遍历，拒绝路径穿越、链接和特殊文件。[ZIP 流](../../src/vla_datacenter/utils/storage/archive.py) 使用 ZIP_STORED 和按需 ZIP64，保留会话目录和相对路径，不创建临时压缩包。响应完成或客户端断开时关闭迭代器，释放会话占用。

## 左臂回放 API

[回放路由](../../src/vla_datacenter/api/replay.py) 只接收会话编号和人工确认，目标角度与夹爪动作均从本机归档读取。三个接口均返回 `state`、`session_id`、`job_id`、`sent`、`total`、`error`，禁止缓存。

| 请求 | 语义 |
| --- | --- |
| `GET /api/replay` | 读取当前或最近一次任务。初始状态 `idle`，编号为空，计数为零，不打开设备 |
| `POST /api/replay/start` | 提交 `{"session_id":"20261228T090148Z-4192bc75a1","confirmed":true}`。整条记录预读成功并取得左臂锁后启动线程，返回 202 |
| `POST /api/replay/stop` | 提交当前任务的 `job_id`，格式为 32 位小写十六进制字符串。返回 202 后继续查询至终态，旧任务编号返回 409 |

任务从 `starting` 进入 `running`，手动停止时显示 `stopping`。终态为 `completed`、`stopped` 或 `failed`。`sent` 仅统计七轴指令均已发出的归档帧，不表示物理到位。启动、执行和停止过程中，`/api/collection/state` 报告 `replaying`，不能同时接管其他运动、开始录制或标定。原有相机预览保持原状。关闭页面不取消任务，服务退出会通知运动线程停止并等待清理。停止请求只对当前回放编号生效，迟到的请求不能中止后续跟随、回位或回放。

1. `DataManager.load_trajectory()` 在任务期间禁止删除记录或改写清单，允许下载和独立播放视频。[轨迹读取](../../src/vla_datacenter/utils/storage/replay.py) 要求已完整保存的 50 Hz、rad 记录。按行检查 `time_ns`、清单帧数、`joints.left` 七轴有限值和跟随模式下的夹爪意图。缺帧、乱序或损坏时拒绝整条记录。
2. [MotionManager](../../src/vla_datacenter/runtime/motion/manager.py) 使用单个左臂控制租约，通过和双臂任务相同的 `_launch()` 启动运动线程，关闭 SDK 自动模式切换。左臂沿用 CAN 下 MOVE_J 或 MOVE_MIT 的反馈规则。发出动作前按 SDK 和现场限位交集保留 2° 余量，逐帧检查相邻角度变化不超过 0.04 rad。反馈过期、失锁、控制周期超时、跟踪误差超过 10° 或夹爪故障都会中止。
3. 建立实测位置持位后，先令空爪张开，再用 `MotionControl.move_to()` 按回 HOME 使用的限速曲线靠近首帧。正式回放逐行直接发送左臂 MIT 目标。[scheduled_frames()](../../src/vla_datacenter/runtime/motion/trajectory.py) 按单调时钟每 20 ms 调度一帧，迟到超过半个周期时重设下次发送时间。保留重复帧，既不插值也不按录像时间戳追发。
4. `gripper.grip_requested` 为真时为 0 夹取，否则为 1 张开。`release_pending` 为真时沿用上一帧，首帧不能处于等待松开状态。`GripperManager.open_follower()` 打开左爪，`GripperWorker.set_target()` 按当前标定和限矩执行二值目标，不重放历史格数。末帧后停止下发关节目标，若夹爪刚切换动作，最多等 100 ms 确认指令发出。关闭串口、断开左臂并释放租约，不追加回位、持位或卸力命令。

## 数据采集 API

[采集路由](../../src/vla_datacenter/api/collection.py) 和 [HOME 路由](../../src/vla_datacenter/api/home.py) 的前缀均为 `/api/collection`。预览动作由 `CameraManager` 处理，影子模式和 HOME 由 `MotionManager` 处理，录制启停由 `CollectionManager` 处理。状态接口通过 [collection_status](../../src/vla_datacenter/runtime/status.py) 合并各管理器的快照，页面可以一次读取当前任务和设备状态。录制中断后若机械臂又发生故障，优先显示运动错误。

| 方法 | 路径 | 行为 |
| --- | --- | --- |
| GET | `/state` | 读取 session、product、state、错误、shadow、preview、control、sdk_auto_motion_mode。ep 为当前已写采样数，ep_saved 为本进程上次保存数，ep_time 为秒 |
| GET | `/home` | 读取 current、内置 versions 和 revision |
| POST | `/home` | 校验 home_deg、via_deg、revision、confirmed，原子替换独立文件并备份旧版 |
| POST | `/actions/{action}` | 只接受 preview_on、preview_off、return_home、shadow_on、shadow_off、start、stop |
| GET | `/cameras/{camera}` | 只读已就绪的 wrist、wrist-full、gemini、depth。返回 multipart/x-mixed-replace，分隔符为 frame |
| GET | `/cameras/{camera}/snapshot` | 只接受 wrist、gemini、depth，返回包含当前镜头图像与双臂关节数据的 ZIP 附件 |

顶层布尔字段 `sdk_auto_motion_mode` 只读，取自 `MotionPair.SDK_AUTO_MOTION_MODE`，当前为 `false`。状态查询无需连接设备。左右臂建立连接时使用同一配置，驱动分别关闭 SDK 自动切换、回读校验并拦截模式请求帧。任一侧关闭失败时终止启动。

动作 JSON 必须含 `session` 和 `confirmed`。空闲时 session 为 null。停止采集要匹配会话 ID。回位还须携带最新 revision。回位、影子启停和停止采集要求 confirmed 为 true。202 表示受理，操作结果以状态接口为准。动作冲突返回 409，格式错误返回 422，资源不可用返回 503。服务不会自动重试动作。旧采集进程、配置、HTTP 和 UDP 通道均不参与运行。

仅 `POST /api/collection/actions/start` 可附带商品标签，例如 `{"session":null,"confirmed":false,"product":{"id":"P001","name":"午餐肉"}}`。商品清单由前端维护。`product` 仅接受 `id`、`name` 两个字符串，编号由 1 至 64 位英文字母、数字、下划线或连字符组成，名称为 1 至 80 个字符，不能含控制字符或首尾空白。无标签时省略该字段。显式传入 `null` 返回 422，其他动作携带商品对象返回 409。

每个 `Recording` 在创建时保存商品快照，写入 `manifest.json` 顶层的 `product`。完整保存及中断时都保留该字段，无标签会话沿用原清单格式。`GET /api/collection/state` 在录制和保存期间返回同一标签，无会话或无标签时 `product` 为 `null`。商品名称不参与文件命名，`samples.jsonl` 行结构保持不变。

`shadow.gripper_open_on_start` 指示是否自动张开左爪。启动期间也允许确认 `shadow_off`，录制和回位期间仍拒绝。运动线程复用录制快照发布 `shadow.follower_grip`，字段为 `width_mm`、`load`、`torque_limit` 和 `phase`。阶段值为 `opening`、`following`、`tightening` 或 `holding`。回位、停止、无有效采样或采样超过 100 ms 时返回 null。状态查询不触发硬件读取。

### 完整鱼眼预览与快照

[X3 解码](../../src/vla_datacenter/inputs/cameras/x3.py) 在同一帧 1440 × 720 双鱼眼中取右侧镜头。`CameraFrame.streams` 保留原有中央 75% 的 540 × 540 JPEG，供缩略图和正式录制使用。`full_view` 单独保存完整 720 × 720 JPEG，供 `wrist-full` 预览和 `wrist` 快照复用。两者共享主机和相机时间戳。

桥接程序保持每条 SDK 视频回调一个 `=IBqq` 记录。Python 端按长度收齐，套接字分段和读取超时不会改变视频包边界。每次连接只建一套解码状态，解码器单线程，创建时以 INFO 记录模式。

- **低延迟路径。** [x3_h264.py](../../src/vla_datacenter/inputs/cameras/x3_h264.py) 仅在首包为已核验的 SPS、PPS 和单个 IDR 切片时启用。每个关键帧都逐字节匹配完整的序列参数集（SPS），并核验图像参数集（PPS）的 SHA-256 指纹。仅用内存副本替换完整 SPS，两个 SPS 经 FFmpeg `trace_headers` 比对，只有 VUI 的 `max_num_reorder_frames` 从 6 变为 0，参考帧数 1 和 `max_dec_frame_buffering` 6 保持不变。完整包直接送入解码器，跳过等待下一包的 Annex B 解析器。
- **持续核验。** 当前 SPS 的帧序号和显示顺序计数（POC）各为 9 位。只接受单切片 IDR 和连续的 P 帧。设备时间须递增、相邻不超过 50 ms。每包必须立即输出一幅同编号的 1440 × 720 图像。拆包、合包、异常顺序、损坏或来源丢失均报错。新 IDR 携带其他参数集时，以原包和新解码器切回常规路径，本次连接不再尝试低延迟。
- **常规路径。** 其他首包和 H.265 保留 `parse()`。按解析器交付的完整字节逐包匹配输入，解析器最多保留一个待交付包。一个 SDK 记录不能唯一对应一幅画面时拒绝猜测标签。不得用固定帧数补偿或将本次 SPS 套到其他固件及分辨率。
- **时间归属。** 给每个送入解码器的包分配递增编号，写入显示时间戳（PTS）。编号只查表，不换算时间。每幅输出用 `frame.pts` 取回一次源包的主机 Unix 纳秒和设备毫秒，后者乘以一百万后用于两路 JPEG。常规路径允许解码延迟和重排，一次返回的多帧依次交给 `read()`。超过 32 个包未匹配时报错以限制积压。关闭时清空半包、待交付帧和映射，重连从首包重新判断。

本地离线回归可在后端仓库运行 `python -m pytest -q test/cameras/test_x3.py`。测试需要相机可选依赖，使用内存套接字、合成 I/P 视频及编码器生成的带 B 帧视频。原始实测视频未保留，测试仅在测试进程内放行合成 PPS。通过离线测试不代表平台已部署或已在设备上复测延迟。

[快照流程](../../src/vla_datacenter/runtime/collection/snapshot.py) 使用已有的 CameraHub，既不启动新相机也不写入录制会话。请求先按左右臂配置建立[只接收的 CAN 监听](../../src/vla_datacenter/drivers/arm/nero/snapshot.py)，再等待主机收到该镜头的新画面，最长 1 秒。每臂按 J1/2、J3/4、J5/6、J7 逐组选择距图像主机接收时间最近的反馈。任一组在前后 150 ms 内都没有有效帧、相机关闭或取帧超时则返回 503，释放两个监听连接。快照不申请控制锁或发送关节指令。

服务仅在内存中生成 `vla-{camera}-YYYYMMDD-HHMMSS-ffffff.zip`，文件名使用主机本地时间。图像按镜头命名为 `wrist.jpg`、`gemini.jpg` 或 `depth.jpg`，深度包还附带无损 16 位毫米图 `depth.png`。`joints.json` 含图像主机时间 `received_ns`、相机设备时间 `device_ns`、双臂角度及原始 CAN 帧。`joints.csv` 每关节一行，记录度、弧度、CAN 时间及相对图像的接收时间差，正值表示 CAN 帧接收更晚。匹配不依赖设备时钟，未进行硬件同步或关节插值。

### 夹爪触发与执行

[双臂循环](../../src/vla_datacenter/runtime/motion/shadow.py) 每轮发送关节目标前调用 `check_before_send()` 检查连接、左爪线程和采样间隔。发送后调用 `GripperPair.step()` 读取右爪与左爪快照，不等待串口运动完成。右爪反馈帧龄和夹爪采样间隔上限均为 100 ms。时间倒退或同一时间戳下数据变化会报错。重复帧不触发操作，也不刷新动作有效期。

1. **启动。** `follow` 在首次启动、重连、回 HOME 后恢复时清空上次意图。双臂保持起始目标，前 5 秒只采样夹爪。之后每个新的右爪反馈触发回弹指令（2080 为 63.985°、0.3 N）。右爪实测进入 56.49° ± 1° 时请求张开左爪。左爪已到达张开目标且新的右爪反馈仍在回弹区，才置 `ready`。期间按压不会被记为下一次抓取。
2. **按压。** 右爪角度 ≤ 19.5° 选择抓取并取消松开计时。首次切到抓取调用一次 `grip()`，目标为当前标定全闭点减 100 格，限矩保持 20%。持续按压或在等待卸力期间重新按下，已下发的抓取目标保持不变。
3. **松开计时。** 按下后首次收到 ≥ 24.26° 的新鲜反馈时，记录 `time.monotonic()` 并清除尚未执行的抓取。两阈值之间延续手柄状态，正在进行的计时继续。等待期间左爪保持已有目标并继续采样，双臂继续跟随。每次收到新鲜反馈才检查经过时间，严格超过 `trigger.release_delay_s` 才允许卸力并张开。恰好 1 秒仍等待。启动、重连、回 HOME 和人工停止均不额外等待这 1 秒。
4. **张开。** 左爪已使能时先 `disable()` 并回读，等待 `load ≤ 50`。每次启动工作线程后的首次张开先 `initialize()` 对齐限矩、加速度和速度上限。张开只调用 `move(1.0)`，目标为当前的 `target_open_count`。运动期间若连续 3 帧 `load > 300`，驱动失能，工作线程报告失败。运行层从开始卸力起计时，张开超时上限为 12 秒。正式跟随期间双臂继续跟随，已下发的张开动作执行完后才处理最新有效意图。
5. **退出。** 正常停止时取消未执行的意图。`ShadowController._drain_grippers()` 在已下发的张开动作返回前维持双臂目标，再给已接管的左爪卸力并关闭连接。影子模式发生反馈异常或断连时按 `release=False` 关闭，不把异常当作松手指令。关闭串口本身不改变扭矩状态，无法据此判断夹爪已松开或仍能保持物体。

工作线程只保存最新意图，有效期从右爪采样时算起 100 ms。相同意图只更新有效期。常规采样轮次之间等待 20 ms，动作变化可提前唤醒。`_read()` 检查型号 2825、ID、故障和待执行指令。托管时还检查位置模式、供电、零点偏移和舵机限位是否覆盖标定区间。接管后检查运行限矩和使能位。温度只读。**这套主从控制流程尚未经过真机联调。**

### 夹爪采样字段

录制样本的 `gripper` 保存最近一次配对快照，未配置夹爪时为 `null`。左右爪异步采样，两个时间戳以 Unix 秒计。

| 字段 | 含义 |
| --- | --- |
| `mode`、`grip_requested` | 对外模式和最新手柄状态。按下为 `true`，松开为 `false`，观察或未就绪时手柄状态为 `null`。 |
| `release_pending` | 松开计时中为 `true`，此时 `grip_requested=false`，左爪尚未因本次松手而卸力。计时结束或取消后为 `false`。 |
| `command_count` | 首次观察到动作切换后的回读时记录该目标的编码器计数，其他采样为 `null`。抓取在下发后回读，张开在到位后回读。 |
| `master_timestamp`、`master_deg`、`master_force_n`、`master_status` | SDK 反馈时间、右爪角度、力反馈（N）和状态字。 |
| `follower_timestamp` | 左爪读取完成时间。张开期间使用驱动缓存首次被采样层看到的时间，同一快照不会重复更新时间。 |
| `follower_count`、`follower_goal`、`follower_offset_raw` | 实测编码器位置、写入的目标位置和零点偏移原值。 |
| `follower_opening`、`follower_mm` | 工作开度按全闭点到张开目标归一化至 0～1。实际指尖间距由编码器位置和机械端点独立换算至 0～178 mm，超过 110 mm 时仍报告实际间距。无标定、偏移不符或无法换算时均为 `null`。 |
| `follower_enabled`、`follower_torque_limit`、`follower_load`、`follower_load_reverse` | 使能位、运行限矩、负载幅值和负载方向位。限矩与负载每格均为 0.1%。 |
| `follower_current_raw`、`follower_voltage_v`、`follower_temperature_c` | 带方向的电流原值、电压（V）和温度（°C）。 |
| `follower_phase` | `opening` 表示等待启动、卸力或张开，`following` 表示张开后待命，`tightening` 表示请求抓取或正在闭合，`holding` 表示已发抓取指令且反馈静止。观察模式为 `null`。 |

松开等待期间，已下发抓取的左爪可处于 `tightening` 或 `holding`。张开期间再次按下右爪，`grip_requested` 可为 `true`，阶段仍为 `opening`。`holding` 和负载读数均不能证明已抓稳。

### 双臂回 HOME

[configs/home.py](../../src/vla_datacenter/configs/home.py) 定义内置点 `CAMDOWN`，从环境变量 `VLA_HOME_FILE` 读取路径，默认使用 `~/.config/vla-datacenter/home.json`。[types/home.py](../../src/vla_datacenter/types/home.py) 定义 `HomeAngles`、`HomePoint` 与 `HomeSnapshot`，校验两组七轴角度、精度和工作限位。[home_config](../../src/vla_datacenter/runtime/motion/home_config.py) 核对版本，内容变化时检查设备空闲。[存储层](../../src/vla_datacenter/utils/storage/home.py) 负责目录锁、备份和原子写入。首次读取缺失的文件会返回内置点，不创建文件或连接机械臂。

跟随中提交 `return_home` 须额外传 `resume_shadow: true`，独立回位省略该字段。请求与影子状态不匹配、正在录制或保存、影子启停中或已有回位任务均返回 409。跟随中回位还须确认当前线程存活、双锁归本服务、两侧七轴速度反馈均在 ±0.02 rad/s 以内。受理后 `state=homing`、`shadow.state=on`、`shadow.busy=true`。

独立回位时，`ArmManager.require_ready(standalone_home=True)` 允许起点进入驱动限位内侧的 2° 余量区。途经点与 HOME 始终按工作限位检查。若接管时的静止实测角处于余量区，`HomeController` 仅对原位持位和首段单调插值使用驱动原始限位。即使剩余角度不足 0.1°，该段也须执行，实测重新进入工作区并满足到位要求后才能继续。后续各段和影子内回位使用原有 2° 余量。

两种回位都沿原关节轨迹执行，不增加抬升段。回程中不发左爪位置或右爪回弹指令。需要卸力时须确认成功才能继续。

- 独立回位仅对托管左爪打开串口并调用 `disable()`，回位结束后关闭。未配置夹爪或处于 `observe` 时跳过。
- 影子内回位保留双锁及连接，先暂停跟随并持位等待已下发的张开动作完成，再给已接管的左爪卸力。沿用双臂目标及右臂重力补偿，用 1 秒逐步恢复持位刚度。
- 双臂到位并静止、各轴距 HOME 不超过 3° 后，`HomeController._open_at_home()` 在 50 Hz 持位循环中调用 `HomeGripper.step()`，让左爪线程执行首次张开流程，到位后卸力。期间检查控制锁、停止请求、双臂位置及周期。任一步失败均终止后续动作。
- 恢复影子时复核双臂静止、位置和对位，重新确认两侧的状态反馈。状态回到 `starting`，重新执行 5 秒观察、右爪回弹确认和左爪张开流程。

[MotionPair.reserve()](../../src/vla_datacenter/runtime/motion/pair.py) 在受理独立回 HOME 或影子启动请求前取得双臂控制锁，按上述流程排查一次旧控制程序。运动线程沿用同一组锁，每侧仅连接一次。核对固件、反馈、驱动状态与静止条件后才能接管。双臂任务读取左臂反馈以及左臂初始化持位时，传入 `allow_unreached_j=True` 允许 MOVE_J 上报未到位。程序保持 SDK 自动切换关闭，逐轴发送 MIT 目标前复核双锁及反馈时效。跟随中回位与录制沿用影子模式的控制会话，启动录制仍核对任务归属、设备反馈和画面时效，不重新加锁或扫描进程。

`MotionControl.establish()` 在首轮发送前开始计时，确认窗口为 150 ms。首轮双臂目标都发完后记录时间，每次检查要求两侧最新状态帧均晚于该时间，左臂反馈 `MOVE_J` 或 `MOVE_MIT`，右臂反馈 `MOVE_MIT`。超时提示取自最近一次检查，不补发指令或补读状态。服务日志附加首轮耗时和左右状态帧相对首轮结束的时间差。任一侧时间差小于或等于零，即使模式符合要求也不能确认。

回位每 20 ms 以双臂最大关节距离规划同一进度，首尾按三次速度曲线加减速。规划峰值 15°/s，加速度上限 1 rad/s²。距目标 3° 内跳过途经点，0.1° 内免发移动目标。各段均等待到位，超时中止。影子启动要求主从差不超过 3°，右臂用 [重力模型](../../src/vla_datacenter/runtime/motion/gravity.py) 渐入 2 秒，再用 3 秒降低刚度。模型基于 2080 右臂安装、旋转 180° 的底座、夹爪及 TCP 处 0.30 kg 附加载荷。运行时只依赖 NumPy。没有碰撞检测或工作区地图。

### 相机与录制

`serve` 在加载 OpenCV 前将 `OPENCV_FOR_THREADS_NUM` 默认设为 1，保留已有环境设置，减少预览线程与运动线程争用 CPU。[CameraHub](../../src/vla_datacenter/runtime/camera/hub.py) 独立启动两台设备。[相机占用检查](../../src/vla_datacenter/inputs/cameras/ownership.py) 先取得本服务的相机独占锁，再用 sysfs 中的 USB 厂商、产品 ID 和型号识别目标 USB 与 V4L2 节点。只有可见的 `/proc/<pid>/fd` 指向目标设备时才报告占用 PID。检测不读取命令行，不依赖其他采集程序。进程权限和并发打开可能影响预检结果，最终以 SDK 打开结果为准。

X3 使用自编译的 CameraSDK 桥，通过私有 socket 传输码流，解码后裁取右镜头中部。Gemini 在 [gemini.py](../../src/vla_datacenter/inputs/cameras/gemini.py) 中请求 640×360 YUYV 彩色流和可硬件对齐的 Y16 深度流，两路均为 30 Hz。Orbbec SDK 开启帧同步和硬件对齐，输出 640×360 彩色和毫米深度。网页深度为伪彩 JPEG，落盘保留 16 位 PNG。

30 Hz 是相机请求频率。验证实际录制频率时，按场次分别对 `samples.jsonl` 中 `images.gemini.received_ns` 和 `images.depth.received_ns` 去重，用独立帧数减一除以首末帧间隔（秒）。重复引用同一帧的采样行只计一次。两路共用帧组接收时间，设备时间另见各自的 `device_ns`。

双臂任务中，`MotionManager` 通过 `MotionSink` 协议向 `CollectionManager` 通知运动开始、采样和中断。左臂回放单独保留进度与错误，不向录制流程发送通知。每个跟随周期只传入关节快照的读取函数和当前夹爪样本。仅在录制中，`CollectionManager.on_sample()` 才读取关节快照和三路相机帧并提交写入队列。结束录制后，运动线程可以继续跟随。

[Recording](../../src/vla_datacenter/runtime/collection/recording.py) 以影子控制周期为采样时机，目标 50 Hz。每个样本关联最近帧，使用主机 Unix 纳秒时间和各设备时间戳，不假定两台相机硬件同步。写线程按帧时间去重，队列上限 50，帧龄上限 500 ms，磁盘预留 1 GiB。每个会话包含 `manifest.json`、`samples.jsonl` 和 `wrist/`、`gemini/`、`depth/`。每行记录 time_ns、joints（左右七轴弧度）、arm_timestamps、gripper 和 images。只有清单状态 complete 才表示完整保存，incomplete 表示中断，recording 也可能是进程被强制退出后的残留。

`arm_timestamps.left` 和 `arm_timestamps.right` 分别保存与该侧关节角同一份反馈中的原始 Unix 秒时间戳。`status_time` 对应控制器状态帧，`angle_times` 依次对应 J1/2、J3/4、J5/6、J7 四组关节角反馈帧。`time_ns` 仍为提交样本时的主机 Unix 纳秒时间。
