# 代码架构与接口

[项目首页](../../README.md) · [业务功能](../design/features.md) · [机械臂测试](../../test/README.md)

## 包结构与调用方向

参考 [3D-PDSE](https://github.com/LtePrince/3D-PDSE/tree/2f0674f47f8e9794858955a6d1f6b224a9385f06/src/pdse) 的可安装 Python 包、入口分离、运行流程与相机输入分层。设备驱动单独放在 `drivers/`，便于隔离厂商 SDK 与操作系统资源。

```text
src/vla_datacenter/
├── __main__.py              python -m vla_datacenter
├── cli/main.py              serve、arm check、arm hold
├── api/
│   ├── app.py               create_app() 创建 FastAPI 实例
│   └── health.py            进程健康检查
├── runtime/
│   ├── devices.py           显式连接与逆序释放
│   └── arm.py               机械臂检查与保持流程
├── types/frames.py          单路数据与帧组
├── inputs/cameras/
│   ├── base.py              Camera 协议
│   └── factory.py           CameraFactory
└── drivers/
    ├── base.py              DeviceDriver 协议
    ├── arm/control.py       按 CAN 通道加锁
    ├── arm/nero.py          pyAgxArm 接入、反馈检查与 MIT 保持
    └── gripper/             预留独立串口夹爪驱动
```

[pyproject.toml](../../pyproject.toml) 将 `vla-datacenter` 注册到 [cli.main:main](../../src/vla_datacenter/cli/main.py)。`python -m vla_datacenter` 调用相同入口。`serve` 才加载 Uvicorn 并调用 [create_app](../../src/vla_datacenter/api/app.py)。[src/main.py](../../src/main.py) 保留旧启动命令 `uv run uvicorn src.main:app`。CLI 的机械臂命令在独立进程内运行，不经 HTTP。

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

超时返回 `None`，故障抛出异常。[CameraFrame](../../src/vla_datacenter/types/frames.py) 保存主机接收的 Unix 纳秒时间戳和至少一路 `StreamFrame`。每路包含唯一名称、编码、不可变字节和可选设备时间戳。不同设备的时钟原点可能不同。单路视频和同步彩色、深度帧组使用同一接口。[相机工厂测试](../../test/test_camera_factory.py) 提供可运行示例，未预注册真实 X3 或 Gemini 驱动。

## NERO 控制流程

[运行层](../../src/vla_datacenter/runtime/arm.py) 为每条命令独立创建 [NeroArm](../../src/vla_datacenter/drivers/arm/nero.py)。驱动参考本地 `umi` 的 `amper` 分支（`ecf27254`），使用其 `software/deployment/adapters/stellar/oversea/third_party/pyAgxArm`。SDK 与 Linux SocketCAN 只在显式使用设备时需要。

1. [控制锁](../../src/vla_datacenter/drivers/arm/control.py) 使用与 UMI 的 `oversea/hw_lock.py` 相同的 Linux `flock`、文件名和持有者字段。默认路径为 `/tmp/stellar_locks/<channel>.lock`，可通过 `STELLAR_LOCK_DIR` 配置。锁忙时在创建 SDK 对象前退出。断开后关闭锁文件描述符，保留文件。
2. `arm check` 只读取状态。核对 CAN 控制模式、示教和错误状态、七轴使能位、每组关节角时间戳和关节限位。SDK 的聚合角度可能用零填补尚未收到的分组，因此还检查 `_parser` 的四组数据。通过 `_ctx` 读取现场 SDK 的 `tx_drops` 计数。更换 SDK 时需复核这两个内部接口。
3. `arm hold` 由 `--execute` 显式触发。查询固件并核对 1.11 或 1.12 后重新做静止检查，冻结当时七关节的弧度值。参考 UMI 的 `bringup_hold.py` 和 `nero_position_validation.py`，以 50 Hz 为目标逐关节调用 `move_mit`，索引 1 至 7，`kp=10`、`kd=0.8`、`v_des=0`、`t_ff=0`。SDK 随指令选择 MIT 模式。控制目标始终使用同一姿态，不跟随之后的测量漂移。
4. 首轮七轴发送完成后要求更新的状态帧确认 `ModeFeedback.MOVE_MIT`。故障、丢帧、反馈中断、超出偏差或退出 MIT 模式都会终止发送。正常和异常退出均断开并释放锁。这里没有自动清错、使能、失能、回 HOME、退出拖动模式或夹爪命令。

初始检查采用 2 秒等待上限、150 ms 反馈时效、200 ms 静止观察和 0.5° 变化上限。保持时间默认 1 秒，最短 0.2 秒，要求在启动后约 150 ms 内确认模式，保持时偏离目标超过 5° 会报错。这些是当前实现的检查参数，尚未经过真机标定。Python 循环不提供硬实时保证。参考 [NERO 驱动文档](https://github.com/agilexrobotics/pyAgxArm/blob/master/docs/nero/nero_api.md#single-joint-mit-control--move_mit)。

CLI 成功返回 0，运行失败返回 1，参数错误返回 2，协作锁忙返回 3，键盘中断返回 130。锁只协调使用同一锁文件的程序，不能替代控制器的状态反馈或阻止独立的 CAN 写入。

## HTTP 与验证

| HTTP 接口           | 成功响应                            |
| ------------------- | ----------------------------------- |
| `GET /health`       | HTTP 200，JSON 为 `{"status":"ok"}` |
| `GET /docs`         | Swagger UI 交互文档                 |
| `GET /openapi.json` | FastAPI 生成的 OpenAPI 描述         |

前端采集和管理路由仍指向旧系统。当前没有暴露机械臂控制 HTTP 路由。测试入口统一在 [test/](../../test/)，包括[控制权](../../test/test_arm_control.py)、[保持指令](../../test/test_arm_hold.py)和[虚拟 CAN 报文](../../test/test_nero_virtual.py)。
