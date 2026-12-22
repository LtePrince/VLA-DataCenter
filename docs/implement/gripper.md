# 夹爪驱动

## 现场配置

[2080 夹爪配置](../../configs/gripper_2080.json) 随仓库维护，依据 2026-12-21 现场主从标定及主端示教参数整理。使用独立的配置副本，运行中不访问旧系统、脚本、UDP 或旧配置目录。只在对应安装上使用，部署前核对 USB 序列号、舵机 ID、零点偏移和两端开度。

```bash
install -d -m 700 "$HOME/.config/vla-datacenter"
install -m 600 configs/gripper_2080.json "$HOME/.config/vla-datacenter/gripper.json"
export VLA_GRIPPER_CONFIG="$HOME/.config/vla-datacenter/gripper.json"
```

服务进程同样需要该环境变量。文件应由服务用户或 root 持有，不可由组或其他用户写入，不接受符号链接、超过 16 KiB 或未知字段。未设置变量时不开启夹爪。只读观察可仅提供 `mode: observe`、`port`、`servo_id` 三个 JSON 字段。观察模式禁止配置回弹和自动使能。

[配置解析](../../src/vla_datacenter/configs/gripper.py) 将有效配置映射到采集状态中的 `shadow.gripper_configured`、`gripper_mode`（off、observe、follow、invalid）、`gripper_managed` 和 `gripper_spring`。这些字段描述配置，读取不接触设备。运行时使用启动时的配置副本，影子中回 HOME 后重新打开前检查配置一致性。

| 字段 | 2080 的值与含义 |
| --- | --- |
| `port`、`servo_id` | 固定 USB by-id 链接，单播 ID 1，1 Mbaud，型号寄存器 2825 的 ST3215 位置模式 |
| `calibration.master_homed` | 现场反馈没有归零位，配置为 false，要求使能且状态严格为 0x40。缺省 true 时只接受 0xC0。不会写零点 |
| `master_closed_deg`、`master_open_deg` | 主端标定为 11.2° 至 100°。闭合过行程只接受至 `master_min_deg` 的 4.1°，越界或回绕中断 |
| `master_travel_offset_mm` | 示教空行程 25 mm。映射宽度为 `(角度 - 11.2) / 88.8 × 204 - 25` mm，目标限制在标定两端各 5 mm 以内的可用区间 |
| `closed_count`、`open_count`、`open_mm`、`offset_raw` | 1921 至 2722 对应 0 至 179 mm，零点寄存器原值 0。可下发的计数为 1944 至 2699 |
| `max_torque_pct`、`min_voltage_v`、`max_voltage_v` | 现有限矩必须大于 0 且不超过 20%，运行电压 10 至 13 V。程序不提高限矩，不修改 EEPROM |
| `manage_follower` | 缺省 false。2080 为 true，接管前要求左端卸力、静止、无负载，供电 11.7 至 13 V、温度 15 至 41°C |
| `master_spring` | 省略则右端只读。2080 设定力 0.3 N，休止读数 56.49° 对应示教行程 51%。现场换算 `(56.49 + 0.226) / 0.8864` 得到 SDK 目标 63.985° |

## 连接与控制

- [GripperPair](../../src/vla_datacenter/runtime/grippers.py) 在双臂持锁后打开两只夹爪。右端借用右臂 SDK，每个连接只注册一次 `agx_gripper`。左端检查可见进程占用，使用排他串口与 TIOCEXCL。220 ms 内需两帧新的主端反馈。双臂 50 Hz 控制线程每隔至少 35 ms 采样一次夹爪，通常为 25 Hz。
- [AgxGripper](../../src/vla_datacenter/drivers/gripper/agx.py) 读取 0x2A8，核对角度模式、状态位、反馈时间和力度。跟随要求力的绝对值不超过 1 N，相邻角度差不超过 10°。只有接管完成后才按配置调用 `move_gripper_deg`。右端的 0x159 回弹指令不会切换手臂模式。左端始终依据主端的实测角度计算目标。
- [ST3215Gripper](../../src/vla_datacenter/drivers/gripper/st3215.py) 一次读取寄存器 3 至 70，核对型号、ID、模式、限位、偏移、使能、负载、温度、故障和待执行写入。读超时 6 ms，写超时 4 ms。校验应答 ID、长度、状态与校验和，兼容半双工回显。
- 启动前 5 秒夹爪只读。左端实测与映射误差上限为 10 个计数。自动接管要求卸力状态持续稳定，反馈目标等于实测位置。如留有旧目标，只在卸力时将其同步到实测位置并回读，随后写 RAM 40 使能，再核对目标、位置、负载和限矩。通过后才允许影子状态变为跟随中。左端已由外部使能且未托管时不会写使能位。
- 首次跟随要求主端主动越过初始误差区。每次最多变化 3 个计数，实测与目标差超过 6 个计数时中断。位置仅写 RAM 41 至 47，加速度 5、时间 0、速度 100。每次使能、回弹或位置写入前检查控制权和反馈时效。应答丢失不重发运动命令。
- 实测距已写目标 4 至 6 个计数时暂停同向推进，使用单调时钟记录首次落后的时刻。每轮继续检查两端状态、锁和负载，允许减小偏差的反向指令。进入主端死区不重置计时。若偏差收敛至 3 个计数以内，按最新主端角度恢复。首个等待满 100 ms 仍未收敛的采样触发停机。控制线程不阻塞，暂停期间不重发左爪目标。
- 退出时只对本次发过使能的左爪卸力。即使 CAN 失锁，仍在当前排他串口请求关闭 RAM 40 并回读两次，仅卸力允许最多尝试三次。失败向操作员报告。右端停止发新指令，不主动失能。

录制的 `gripper` 样本包含两端时间、主端角度/力/状态字、从端计数/反馈的目标/偏移/宽度/使能/限矩/电压/温度和本轮位置命令。相同时间戳表示重用最近一次采样。没有写入跟随位置时 `command_count` 为 null。

## 验证范围

`test_gripper_2080.py` 和 `test_st3215_feedback.py` 回放现场反馈，使用内存串口验证对位、启停、重新接管和故障退出。`test_gripper_virtual.py` 用 v111 SDK 和虚拟 CAN 核对实际回弹报文。`test_gripper_shadow.py` 和 `test_arm_gripper_integration.py` 验证驱动边界和与双臂的协作。

2026-12-23 在 2080 经现场确认完成一次独立的左爪空载对位。起点 1938，旧目标 2279。卸力状态同步原位目标并回读，原位使能后分步张开至 2274（标定约 78.9 mm），卸力后复查位置和目标均为 2274。右爪只监听到 56.43°，对应 2274。该次操作没有启动影子模式，未验证右爪主动回弹、双爪动态跟随或带载夹取。
