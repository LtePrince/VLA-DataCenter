# 夹爪驱动

## 生命周期

[create_gripper_pair(right_arm, check)](../../src/vla_datacenter/runtime/grippers.py) 从 [configs/gripper.py](../../src/vla_datacenter/configs/gripper.py) 加载配置。没有 `VLA_GRIPPER_CONFIG` 时返回 `None`，不导入 pyserial、不访问设备。指定路径必须指向本项目独立维护的 JSON 文件。驱动不调用旧脚本、UDP 中继、配置文件或控制服务。

[Gripper](../../src/vla_datacenter/drivers/gripper/base.py) 统一 `open()`、`read()` 和 `close()`。`AgxGripper` 从右臂 SDK 读取不可变的 `MasterSample`，只提供反馈。`ST3215Gripper` 管理串口并返回 `ServoState`，仅跟随模式允许写入。两者由 `GripperPair` 配对，先开主端再开从端，关闭顺序相反。串口打开失败也会停用主端。

- `open()` 在双臂持锁后创建串口链路。每个右臂 SDK 实例只注册一次 `agx_gripper`。串口打开后在 220 ms 的等待窗口内寻找两帧不同的新反馈，验证两侧状态，期间不下发位置。重复开启影子模式会复用同一个夹爪对象，若配置已更改需要先断开并重新连接双臂。
- `step()` 由双臂运动线程同步调用。每隔至少 35 ms 采样一次，在 50 Hz 的调用下通常为 25 Hz。中间周期返回上次样本的副本。记录端可通过时间戳识别重复样本。
- `check()` 必须核验当前进程仍持有两条 CAN 通道的控制锁并排查冲突，有异常时抛出。每次轮询、串口读请求和实际写入前均执行校验。右臂 SDK 必须保持连接且无通信故障。
- `close()` 可重复调用，释放串口并清空快照，不发送任何指令。右臂连接由双臂控制器释放。错误向调用方传播，禁止静默恢复或改成模拟模式。

## 配置契约

文件应由服务用户或 root 持有，不允许组或其他用户写入，建议权限 `0600`。不接受符号链接、超过 16 KiB 的文件或未知字段。配置在开启时读取，运行期间不热更新。只读配置的格式如下，端口使用占位名称。

```json
{
  "mode": "observe",
  "port": "/dev/serial/by-id/usb-REPLACE_WITH_VERIFIED_DEVICE",
  "servo_id": 1
}
```

`port` 必须是固定 USB 设备标识，解析后应指向 Linux `ttyACM` 或 `ttyUSB` 字符设备。打开前检查可见进程的串口占用，打开后使用排他锁与 `TIOCEXCL`。进程可见性受系统权限限制。只支持 1 至 253 的单播 ID、1 Mbaud、位置模式及设备型号寄存器为 2825 的 ST3215。

`mode` 必须显式为 `observe` 或 `follow`。后者还必须提供完整的 `calibration` 对象，前者可以省略。缺失、无效配置在显式配置时会阻止启动。以下数值范围是驱动的准入条件，不能替代实测标定。

| 字段 | 单位与约束 |
| --- | --- |
| `master_closed_deg`、`master_open_deg` | 主夹爪闭合和打开角度，5° 至 100° 内递增，跨度至少 20° |
| `closed_count`、`open_count` | 从夹爪闭合和张开计数，单圈 0 至 4095 内递增，跨度 600 至 1300，不能跨零 |
| `open_mm` | 指垫接触时以 0 mm 为起点，实测全开宽度 100 至 200 mm |
| `offset_raw` | 舵机 31、32 号寄存器的小端无符号原值，0 至 4095。只用于核验，不写回 |
| `max_torque_pct` | 允许的现有扭矩上限，整数 1 至 20。当前限矩寄存器必须大于 0 且不超过该值的 10 倍 |
| `min_voltage_v`、`max_voltage_v` | 当前供电必须落入经核实的电压范围，两个端点在 5 至 13 V 内递增 |

## 数据与写入约束

`agx.py` 从 SDK 读取 0x2A8 角度反馈，拒绝宽度模式、故障码和跨帧变化。反馈时间与控制间隔不得超过 100 ms。跟随还要求主端状态字为 0xC0，夹持力绝对值不超过 1 N，角度在标定范围且相邻差不超过 10°。不会把 100° 附近回绕到 0° 的数据解释为闭合。跟随时从端必须已使能，温度在 0 至 55°C 开区间，负载原值低于限矩，并满足电压、偏移、角度限位与位置条件。

`st3215.py` 每轮以一次 READ 读取寄存器 3 至 70。请求和响应使用小端编码，核对响应 ID、长度、错误字节与校验和，可识别半双工回显。读超时 6 ms，写超时 4 ms。首次对位要求静止、实测与映射目标差不超过 10 个计数、当前目标与实测差不超过 3 个计数。过渡结束后主端必须主动越过初始对位误差区才允许首次移动。随后按标定线性插值，两端各留至少 5 mm，目标变化小于 3 个计数时不写。单次最多调整 3 个计数，实际与新旧目标相差均不得超过 6 个计数。只允许写 RAM 41 至 47 号寄存器，加速度值 5、时间 0、速度值 100。确认包丢失即退出，下次读取还会核对舵机实际目标。

样本包含 `mode`、`master_timestamp`、`master_deg`、`master_force_n`、`follower_timestamp`、`follower_count`、`follower_offset_raw`、`follower_mm`、`follower_enabled`、`follower_torque_limit`、`follower_voltage_v`、`follower_temperature_c`、`command_count`。时间为 Unix 秒，主端取 CAN 帧时间，从端取串口读取完成时刻。宽度无法换算时为 `null`，本次采样未写入时 `command_count` 为 `null`。

`test/test_gripper_shadow.py` 和 `test/test_arm_gripper_integration.py` 用内存应答包、模拟 SDK 与虚拟时钟测试。仍需另行验证现场串口连续读取的支持情况、时延、反馈频率、校准与机械表现。
