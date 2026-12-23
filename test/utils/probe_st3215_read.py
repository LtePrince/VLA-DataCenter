"""2080 左爪只读检查。仅发送 PING、READ，不经过夹爪驱动。"""

import argparse
import json
import sys

from vla_datacenter.configs.gripper import load_gripper_config
from vla_datacenter.utils.communication import SerialConfig, SerialLink
from vla_datacenter.utils.protocol import ST3215Protocol


def read_status(protocol: ST3215Protocol, servo_id: int) -> dict:
    protocol.ping(servo_id)
    # 从 0 开始读，返回值的下标与寄存器地址一致。
    data = protocol.read_registers(servo_id, 0, 71)

    def word(address):
        return int.from_bytes(data[address : address + 2], "little")

    if word(3) != 2825 or data[5] != servo_id:
        raise RuntimeError(f"舵机型号或 ID 不符，读到 {word(3)} / {data[5]}")
    return {
        "ping": "ok",
        "model": word(3),
        "id": data[5],
        "reply_level": data[8],
        "mode": data[33],
        "torque_enable": data[40],
        "goal": word(42),
        "limit_pct": word(48) / 10,
        "position": word(56),
        "speed_raw": word(58),
        "load_raw": word(60),
        "voltage_v": data[62] / 10,
        "temperature_c": data[63],
        "pending": data[64],
        "fault": data[65],
        "moving": data[66],
        "feedback_goal": word(67),
        "current_raw": word(69),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--execute", action="store_true", help="连接串口并读取反馈")
    if not parser.parse_args(argv).execute:
        print("未连接设备。加 --execute 执行 PING 和只读检查。")
        return 0

    try:
        config = load_gripper_config()
        if config is None:
            raise RuntimeError("请指定 VLA_GRIPPER_CONFIG")
        with SerialLink(SerialConfig(config.port)) as link:
            result = read_status(ST3215Protocol(link), config.servo_id)
        print(json.dumps({"port": config.port, **result}, ensure_ascii=False))
        return 0
    except (OSError, RuntimeError, ValueError) as exc:
        print(f"读取失败，{exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
