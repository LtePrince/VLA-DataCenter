"""2080 左爪扭矩开关测试。只写 RAM 40 一次，不发位置或限矩指令。"""

import argparse
import sys
import time

from vla_datacenter.configs.gripper import load_gripper_config
from vla_datacenter.types.st3215 import Register, TorqueSwitch
from vla_datacenter.utils.communication import SerialConfig, SerialLink
from vla_datacenter.utils.protocol import ST3215Protocol


def set_torque(protocol: ST3215Protocol, servo_id: int, *, enable: bool) -> None:
    protocol.ping(servo_id)
    data = protocol.read_registers(servo_id, 0, 71)

    def word(address):
        return int.from_bytes(data[address : address + 2], "little")

    if word(3) != 2825 or data[5] != servo_id or data[8] != 1:
        raise RuntimeError("型号、ID 或写应答级别不符")
    target = TorqueSwitch.ENABLE if enable else TorqueSwitch.DISABLE
    address = Register.TORQUE_ENABLE
    print(
        f"ID {servo_id}，RAM {address}={data[address]}，目标 {word(42)}，"
        f"实测 {word(56)}，反馈目标 {word(67)}，限矩 {word(48) / 10:g}%"
    )
    if enable:
        # 失能后 RAM 42 仍可能保存旧目标，不能直接带着旧目标上力。
        if not word(42) == word(56) == word(67):
            raise RuntimeError("目标与实测位置不一致，未使能")
        if data[33] or data[64] or data[65] or data[66] or word(58):
            raise RuntimeError("未确认处于静止、无故障的位置模式，未使能")
        if not 0 < word(48) <= 200 or word(60) or (word(69) & 0x7FFF) > 4:
            raise RuntimeError("未确认空载或运行限矩超过 20%，未使能")

    print(f"向 RAM {address} 写入 {target}，退出后不自动切换状态。", flush=True)
    protocol.write_registers(servo_id, address, bytes((target,)))
    # 使能位可能滞后一帧。只回读，不重发写指令。
    samples = []
    for _ in range(3):
        time.sleep(0.003)
        samples.append(protocol.read_registers(servo_id, address, 1)[0])
    print(f"RAM {address} 回读 {samples}")
    if samples[-2:] != [target, target]:
        raise RuntimeError("连续两次回读未确认目标状态")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("action", choices=("enable", "disable"))
    parser.add_argument("--execute", action="store_true", help="确认现场安全后写入")
    args = parser.parse_args(argv)
    if not args.execute:
        print(f"预览 {args.action}，未连接设备。加 --execute 才会写 RAM 40。")
        return 0

    import fcntl
    import termios

    try:
        config = load_gripper_config()
        if config is None or not config.manage_follower:
            raise RuntimeError("VLA_GRIPPER_CONFIG 未配置托管左爪")
        with SerialLink(SerialConfig(config.port)) as link:
            fcntl.ioctl(link.fileno(), termios.TIOCEXCL)
            set_torque(
                ST3215Protocol(link), config.servo_id, enable=args.action == "enable"
            )
        return 0
    except (OSError, RuntimeError, ValueError) as exc:
        print(f"测试中止，{exc}。请只读核实当前状态，未重发。", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
