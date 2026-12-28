# VLA-DataCenter

机器人示范数据采集后端。参考 [3D-PDSE 的源码结构](https://github.com/LtePrince/3D-PDSE/tree/2f0674f47f8e9794858955a6d1f6b224a9385f06/src/pdse)，提供独立 CLI 和 FastAPI 入口。通过 FastAPI 提供七轴反馈、电机参数查询、单臂初始化与模式切换、双臂 HOME、影子跟随、三路预览、采集与记录管理。保留单臂检查和保持 CLI。

## 启动

在本目录使用 uv 和 Python 3.12。命令行入口 `vla-datacenter` 和 `python -m vla_datacenter` 调用相同的参数解析和运行逻辑。

```sh
uv sync --locked --inexact
uv run vla-datacenter --help
uv run python -m vla_datacenter --version
uv run vla-datacenter serve --reload
```

默认监听 `127.0.0.1:8000`。可访问 [健康检查](http://127.0.0.1:8000/health)、[Swagger UI](http://127.0.0.1:8000/docs) 和 [OpenAPI](http://127.0.0.1:8000/openapi.json)。启动服务不会加载机械臂 SDK 或打开设备。

## 机械臂依赖

[requirements-arm.txt](requirements-arm.txt) 将官方 pyAgxArm 固定在 [d90e234](https://github.com/agilexrobotics/pyAgxArm/tree/d90e234ba8e408cfa964b38aa9120b3131fc9f85)。它和旧版 SDK 的包版本号均为 1.0.0。首次安装或从旧版迁移时，在本项目的 `.venv` 中执行下列命令。后续同步环境时用 `--inexact` 保留硬件依赖。

```sh
uv pip install --reinstall-package pyagxarm -r requirements-arm.txt
```

[NERO 通信与控制](docs/implement/architecture.md#nero-通信与控制) 说明 SDK 控制连接、被动反馈和参数查询的区别。驱动层的七轴使能与失能可用[虚拟 CAN 测试](test/arm/test_nero_power.py)验证，服务没有新增独立的使能或失能接口。

## 左右臂配置

与 `src/` 同级的 [configs/](configs/) 存放现场配置。[配置包](src/vla_datacenter/configs/) 统一读取和校验。每侧只需设置 `channel` 和 `firmware_version`，固件版本要保留引号。

| 机械臂 | 配置文件 | CAN 通道 | 实测固件 | SDK 驱动 |
| --- | --- | --- | --- | --- |
| 左臂（从臂） | [left_arm.toml](configs/left_arm.toml) | `can_nero_left` | 1.23 | `v121` |
| 右臂（主臂） | [right_arm.toml](configs/right_arm.toml) | `can_nero_right` | 1.11 | `v111` |

根据[官方固件表](https://github.com/agilexrobotics/pyAgxArm/blob/d90e234ba8e408cfa964b38aa9120b3131fc9f85/docs/nero/firmware_reference.md)，1.21 及以上使用 `v121`，1.20 使用 `v120`。两臂共用 SDK，按各自固件创建独立驱动。更换 SDK 不会刷写机械臂固件。运动模式仍以控制器的新反馈为准。

回 HOME、影子模式和原位保持在发送运动指令前还会读取设备固件，核对驱动兼容性。修改文件后重启服务生效。其他机器可通过 `VLA_CONFIG_DIR` 指向另一份包含两个同名 TOML 文件的配置目录。查看当前配置无需打开设备。

```sh
.venv/bin/python -c 'from vla_datacenter.configs import get_arms; print(get_arms())'
```

## 独立采集服务

[Runtime](docs/implement/architecture.md#runtime-与管理器) 独立于 HTTP，分别管理机械臂、夹爪、相机、运动任务、录制会话、采集数据和资源权限。各功能的入口与调用关系见[按操作查找代码](docs/implement/architecture.md#按操作查找代码)。双臂任务中，左臂和右臂各有一个 [Arm](src/vla_datacenter/drivers/arm/base.py) 对象，由 `MotionPair` 同步控制。`GripperPair` 读取右侧 AGX 手柄，`GripperWorker` 在独立线程中操作左侧 ST3215 串口。

现场使用一个服务进程，绑定回环地址，禁用热重载。VLA-DataPanel 通过同源路由连接此服务。没有登录鉴权，只在可信主机和 SSH 隧道内使用。设备动作必须由操作员显式发起。所有工作线程均在服务端运行，关闭浏览器或断开隧道不会停止运动和录制。

2080 使用 Python 3.12、厂商 CameraSDK 2.1.8 和 Orbbec SDK 2.1.3。以下命令在已安装 pyAgxArm 的环境中执行。`CAMERA_SDK` 指向厂商 SDK 根目录。只安装 Orbbec 原生绑定，避免其示例程序所需的另一套 OpenCV、PyAV 和桌面依赖覆盖本项目的版本。

```sh
uv sync --frozen --inexact --extra cameras --extra teleop
uv pip install --no-deps pyorbbecsdk2==2.1.3
g++ -O2 -std=c++17 -pthread src/vla_datacenter/inputs/cameras/x3_capture.cpp \
  -I"$CAMERA_SDK/include" -L"$CAMERA_SDK/lib" -Wl,-rpath,"$CAMERA_SDK/lib" \
  -lCameraSDK -o .venv/bin/vla-x3-capture
.venv/bin/vla-datacenter serve
```

- `VLA_X3_BRIDGE` 可指定自编译的 X3 采集程序绝对路径。Gemini 同时提供彩色和深度。
- `VLA_HOME_FILE` 默认指向 `~/.config/vla-datacenter/home.json`。首次读取使用内置的相机朝下版本，保存时才写文件。
- `VLA_DATA_DIR` 默认为 `~/.local/share/vla-datacenter/recordings`。每次采集生成一个独立目录。DataPanel 可通过[数据管理接口](docs/implement/architecture.md#数据管理-api)查看记录与磁盘空间，单条或批量下载 ZIP、确认后永久删除。
- `VLA_GRIPPER_CONFIG` 指向夹爪配置文件。未配置时仅控制双臂，夹爪数据为空。`observe` 只采样，`follow` 由右爪触发左爪抓取和张开。旧版连续跟随配置不兼容。请按 [2080 配置](configs/gripper_2080.json) 核对设备序列号、标定和触发角，更新现场副本。文件须归服务用户或 root 所有，组和其他用户不可写，建议权限 `0600`。

启动运动前需在现场核对安装方式、载荷、路径、夹爪状态和硬件急停，退出其他控制和相机程序。服务没有环境避障功能。只有人工确认的单臂初始化会发送关节清错和按需使能指令。服务启动、回 HOME 和影子模式都不会代为初始化机械臂。

**2080 启动影子、重连和回 HOME 后恢复跟随时会自动张开左爪。** 先放下物体，留出张爪空间，保持双臂不动并松开右爪。启动观察 5 秒后，右爪须回到 56.49° ± 1°，左爪张开到位后才允许跟随。详见[采集流程](docs/design/features.md#独立采集流程)。

跟随中将右爪捏至 19.5° 或以下触发抓取。松至 24.26° 或以上开始计时，**超过 1 秒后收到新的有效反馈，左爪才卸力并张开**（`trigger.release_delay_s=1.0`）。两阈值之间保留手柄状态，重新捏至 19.5° 或以下取消计时。等待期间左爪保持原目标，双臂继续跟随。启动、回 HOME 和人工停止无需额外等待这 1 秒。

拆装 ST3215 后，可在 DataPanel「设置 → 左夹爪标定」中[自动测量全闭和全开位置](docs/design/features.md#左夹爪自动标定)。先停止录制、影子模式和回 HOME，确认空爪且开合路径无人、无遮挡。对比结果后点击「保存标定结果」，下次连接夹爪时生效。标定保存实测的两个机械端点。2080 的完整指尖间距为 0～178 mm，日常张开目标由 `calibration.target_open_mm` 指定，当前为 110 mm。每次重新标定后按新行程换算目标格数，夹持目标仍按全闭点减 100 格计算。服务用户需要对现场配置及其所在目录有写权限。

行程标定正确后，可在同一位置选择[速度校正](docs/design/features.md#左夹爪速度校正)。确认空爪且开合范围已清空后，夹爪会张开至工作间距，再闭合一次。全闭附近实测负载达到 20% 时结束计时并失能。程序按目标闭合耗时 `target_close_s`（默认 1 秒）自动校正并保存开合共用的 `speed`，加速度不变。

左爪限矩为 20%。**这套[夹爪控制流程](docs/implement/architecture.md#夹爪触发与执行)尚未经过真机联调。** 面板保持状态不能证明已抓稳。正常停止会卸力，设备断连时程序不会代替操作者发出松开指令。

## 只读关节与末端位姿 API

在有 NERO 关节反馈的 Linux 主机上启动服务。查询下列任一接口都会在对应的 SocketCAN 通道上短暂监听，读取后关闭。无需获取控制权或运行保持命令。

```sh
curl -fsS http://127.0.0.1:8000/api/arms/left/joints
curl -fsS http://127.0.0.1:8000/api/arms/right/joints
```

同一次查询返回七轴反馈、电机诊断和末端法兰位姿。每轴分别报告母线和电机电流（mA）、电压（V）、驱动与电机温度（°C）和保护标志。`position_m` 为 XYZ 位置（米），`orientation_rad` 为 Rx、Ry、Rz 姿态角（弧度）。位姿反馈不完整时两项均为 `null`，七轴反馈仍可单独使用。

前端服务设置 `DATACENTER_BACKEND_URL=http://127.0.0.1:8000`，浏览器通过前端同源路由读取。服务器本地部署时只需转发前端端口。若设备或 SDK 不可用，关节请求返回 HTTP 503，健康检查仍可用。字段和时效见[实现文档](docs/implement/architecture.md)。

## 手动读取电机参数

在 DataPanel 的「电机状态」点击「刷新」，通过空请求 `POST /api/arms/{side}/parameters` 查询当前臂的七轴限位、速度和加速度上限、碰撞等级及末端参数。`side` 为 `left` 或 `right`。该接口会发送固定的 CAN 查询帧，不申请控制权、不改写参数、不发送运动指令。关节反馈轮询不会触发这些查询。

## 相机快照

在 DataPanel 开启预览后放大画面，点击「快照」即可下载包含当前镜头图像、`joints.json`、`joints.csv` 的 ZIP。腕部使用完整右侧鱼眼图，缩略图和正式录制保持原有裁切。详见[快照接口与时间戳](docs/implement/architecture.md#完整鱼眼预览与快照)。

## 初始化机械臂

在 DataPanel 采集页的控制面板点击所选臂的「初始化机械臂」。先终止上位机任务并停止其他控制，确认机械臂静止且可靠支撑、运动范围内无人、硬件急停可用。操作员确认后，`POST /api/arms/{side}/initialize` 核对反馈和固件，发送关节清错指令，按需使能七轴并请求切换到 CAN 和 MOVE_MIT，按实测姿态发送 MIT 持位目标约 1 秒。

左臂由操作员确认静止，程序不再根据关节速度和角度变化判断静止。持位时允许 CAN 下的 MOVE_J 或 MOVE_MIT，MOVE_J 显示未到位也可完成初始化。右臂仍自动检查静止并要求 CAN 和 MOVE_MIT。接口返回持位结束时的实际模式。

**机械臂可能移动或下坠。** 初始化结束后程序停止发送目标并释放控制锁，不能保证机械臂继续持位。即使初始化失败或页面超时，机械臂也可能已使能或已切换模式。请保持支撑并核对实际反馈。详见[操作流程](docs/design/features.md#初始化机械臂)和[接口契约](docs/implement/architecture.md#单臂上电初始化)。

## 人工模式切换

操作员在 DataPanel 的采集控制面板选择单臂及目标模式，核对速度百分比和现场条件后，通过 `POST /api/arms/{side}/mode` 发起一次请求。此操作会改变控制器配置。切换期间不发送持位目标，机械臂可能下坠，操作前须停止其他控制并可靠支撑。结果不明确时先核对设备反馈。

回 HOME、启动影子和录制都要求双臂处于 `CAN_CTRL`。左臂可反馈 `MOVE_J` 或 `MOVE_MIT`，右臂须反馈 `MOVE_MIT`。左臂显示 `MOVE_J` 未到位时也可启动。回 HOME 和跟随直接发送 MIT 关节指令，不自动切换模式。启动影子还要求每轴对位误差不超过 3°。

**回 HOME 前先放下物体，清空双臂回程和左爪张开空间。** 2080 会先给左爪卸力，双臂按原路径回 HOME。确认双臂到位后，左爪张开到配置的指尖间距并卸力。全程不额外抬升。

- 独立回位允许从驱动限位内的 2° 工作余量区起步，首段按实测姿态向工作区内插值。途经点、HOME 和影子内回位仍保留 2° 余量。
- 独立回位只连接托管左爪。未配置夹爪或使用 `observe` 时只操作双臂。配置无效或卸力未确认时中止。
- 影子模式内先停止录制并等保存完成。回位时暂停跟随并保留双锁与连接。回位完成后，和首次启动一样，等左右夹爪对位后再跟随。松开右爪，等面板显示已开启再操作。对位期间可停止启动，不能采集。

每次人工初始化机械臂、切换模式、执行机械臂 CLI 命令、独立回 HOME 或启动影子模式时，服务先按通道名顺序取得所需协作锁，再在打开驱动前检查一次已知的旧控制程序。任一步失败都会释放已取得的锁。运行期间继续核验持锁状态和设备反馈，不再后台扫描进程。影子模式内回 HOME 和录制沿用已持有的锁。协作锁无法阻止绕过锁的外部程序写 CAN，操作期间请保持其他控制程序关闭。

## 机械臂 CLI

```sh
uv run vla-datacenter arm check --help
uv run vla-datacenter arm hold --help
```

单臂命令可通过 `--side left` 或 `--side right` 使用对应配置。仍可成对指定 `--channel` 与 `--firmware` 手动选择通道和驱动。

- `arm check` 尝试获取指定 CAN 通道的协作锁，检查控制器状态和七轴反馈，随后释放。不会发送运动指令。
- `arm hold` 需要完整的 `--execute` 才能发送实际的 MIT 保持指令。该臂须已处于 CAN 和 MOVE_MIT。程序重新获取锁、核对固件，并固定当前测得的七个关节角作为目标。

真机命令和使用边界见 [机械臂测试说明](test/README.md)。当前只在模拟驱动和虚拟 CAN 上验证。上述两条 CLI 命令不会上电使能、强制切换控制权、失能或急停。

## 项目文档

- [业务功能与流程](docs/design/features.md) 说明设备、采集和管理业务的现状与边界。
- [代码架构与接口](docs/implement/architecture.md) 说明 CLI、运行流程、相机工厂、驱动和 HTTP 接口之间的关系。

## 验证

```sh
uv run ruff check .
uv run ruff format --check .
uv run pytest -q -rs
```

测试放在 `test/`。所有自动测试都使用模拟驱动或内存 CAN 总线。没有安装 SDK 时，pytest 会跳过虚拟 CAN 集成测试。
