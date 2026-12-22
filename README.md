# VLA-DataCenter

机器人示范数据采集后端。参考 [3D-PDSE 的源码结构](https://github.com/LtePrince/3D-PDSE/tree/2f0674f47f8e9794858955a6d1f6b224a9385f06/src/pdse)，提供独立 CLI 和 FastAPI 入口。通过 FastAPI 提供七轴反馈、电机参数查询、双臂 HOME、影子跟随、三路预览和采集。保留单臂检查和保持 CLI。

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

使用同级 `umi` 仓库 `amper` 分支所带的 pyAgxArm。此版本含 CAN 丢帧统计，按需安装到当前项目的 `.venv`。它是本地可选依赖，未写入通用锁文件。同步环境时使用 `--inexact` 保留已额外安装的 SDK。

```sh
uv pip install ../umi/software/deployment/adapters/stellar/oversea/third_party/pyAgxArm 'python-can>=4.3,<5'
```

## 左右臂配置

与 `src/` 同级的 [configs/](configs/) 存放现场配置。[配置包](src/vla_datacenter/configs/) 统一读取和校验。每侧只需设置 `channel` 和 `firmware_version`，固件版本要保留引号。

| 机械臂 | 配置文件 | CAN 通道 | 实测固件 | SDK 驱动 |
| --- | --- | --- | --- | --- |
| 左臂（从臂） | [left_arm.toml](configs/left_arm.toml) | `can_nero_left` | 1.23 | `v112` |
| 右臂（主臂） | [right_arm.toml](configs/right_arm.toml) | `can_nero_right` | 1.11 | `v111` |

表中使用现场 UMI 版 pyAgxArm 1.0.0 的驱动名。它把 1.12 及以上固件归入 `v112`。[新版 SDK 固件表](https://github.com/agilexrobotics/pyAgxArm/blob/master/docs/nero/firmware_reference.md) 对 1.21 及以上指定 `v121`，现场 SDK 没有这个选项。读取固件和关节成功后，仍需独立验证运动模式切换。

回 HOME、影子模式和原位保持在发送运动指令前还会读取设备固件，核对驱动兼容性。修改文件后重启服务生效。其他机器可通过 `VLA_CONFIG_DIR` 指向另一份包含两个同名 TOML 文件的配置目录。查看当前配置无需打开设备。

```sh
.venv/bin/python -c 'from vla_datacenter.configs import get_arms; print(get_arms())'
```

## 独立采集服务

左右臂各有一个 [Arm](src/vla_datacenter/drivers/arm/base.py) 对象，由 `MotionPair` 同步控制。配置夹爪后，右侧 AGX 和左侧 ST3215 各自实现 [Gripper](src/vla_datacenter/drivers/gripper/base.py) 接口，由 `GripperPair` 负责主从对位和跟随。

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
- `VLA_DATA_DIR` 默认为 `~/.local/share/vla-datacenter/recordings`。每次采集生成一个独立目录。
- `VLA_GRIPPER_CONFIG` 未配置时仅控制双臂，夹爪数据为空。启用方法见[夹爪配置](docs/implement/gripper.md)。

上线验证限于只读查询、模拟硬件及虚拟 CAN。启动运动前需在现场核对安装方式、载荷、路径、夹爪状态和硬件急停，退出其他控制和相机程序。服务没有环境避障功能，也不会自动使能或清错。控制锁不能阻止绕过锁的外部程序写 CAN。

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

## 机械臂 CLI

```sh
uv run vla-datacenter arm check --help
uv run vla-datacenter arm hold --help
```

单臂命令可通过 `--side left` 或 `--side right` 使用对应配置。仍可成对指定 `--channel` 与 `--firmware` 手动选择通道和驱动。

- `arm check` 尝试获取指定 CAN 通道的协作锁，检查控制器状态和七轴反馈，随后释放。不会发送运动指令。
- `arm hold` 需要完整的 `--execute` 才能发送实际的 MIT 保持指令。它会重新获取锁、核对固件，并固定当前测得的七个关节角作为目标。

真机命令和使用边界见 [机械臂测试说明](test/README.md)。当前只在模拟驱动和虚拟 CAN 上验证。程序不负责上电使能、控制权强制切换、失能或急停。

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
