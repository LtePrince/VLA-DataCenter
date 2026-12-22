# VLA-DataCenter

机器人示范数据采集后端。参考 [3D-PDSE 的源码结构](https://github.com/LtePrince/3D-PDSE/tree/2f0674f47f8e9794858955a6d1f6b224a9385f06/src/pdse)，提供独立 CLI 和 FastAPI 入口。HTTP 服务提供七轴反馈、电机参数查询、健康检查和文档。机械臂控制由本地 CLI 显式发起。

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

## 只读关节与末端位姿 API

在已有 NERO v1.11 或 v1.12 反馈的 Linux 主机上启动服务。查询下列任一接口都会在对应的 SocketCAN 通道上短暂监听，读取后关闭。无需获取控制权或运行保持命令。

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
