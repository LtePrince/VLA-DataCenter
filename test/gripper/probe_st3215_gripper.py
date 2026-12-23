"""通过 ST3215Gripper 单次读取、使能或失能 2080 左夹爪。"""

import argparse
import sys

from vla_datacenter.configs.gripper import load_gripper_config
from vla_datacenter.configs.st3215gripper import ST3215GripperConfig
from vla_datacenter.drivers.gripper.base import ServoState
from vla_datacenter.drivers.gripper.st3215gripper import ST3215Gripper
from vla_datacenter.types.st3215 import ServoMode


def check_enable(state: ServoState, limit: int) -> None:
    """沿用左爪扭矩测试的原位检查。失能时目标寄存器可能保留旧值。"""
    if not state.goal == state.position == state.feedback_goal:
        raise RuntimeError("目标、实测位置和反馈目标不一致，未使能")
    if state.mode != ServoMode.POSITION or state.pending or state.fault:
        raise RuntimeError("模式、待执行指令或故障状态异常，未使能")
    if state.moving or state.speed or state.load or abs(state.current) > 4:
        raise RuntimeError("未确认静止空载，未使能")
    if not 0 < state.torque <= limit:
        raise RuntimeError(f"运行限矩不在 0～{limit / 10:g}% 的有效范围内，未使能")


def probe(action: str) -> None:
    config = load_gripper_config()
    if config is None or config.calibration is None:
        raise RuntimeError("请用 VLA_GRIPPER_CONFIG 指定带标定的夹爪配置")
    if action != "read" and not config.manage_follower:
        raise RuntimeError("配置未允许控制左爪")

    cal = config.calibration
    # 只用标定值换算开度和核对限矩，测试不下发运动参数。
    params = ST3215GripperConfig(
        closed_count=cal.closed_count,
        open_count=cal.open_count,
        speed=100,
        acceleration=5,
        torque_limit=cal.max_torque_pct * 10,
    )
    gripper = ST3215Gripper(config.port, config.servo_id, params)
    gripper.open()
    try:
        gripper.ping()
        before = gripper.read()
        print(f"当前状态 {before}", flush=True)
        if before.model != 2825 or before.servo_id != config.servo_id:
            raise RuntimeError("左爪型号或 ID 不符")
        if action == "read":
            return
        if action == "enable":
            check_enable(before, params.torque_limit)
            gripper.enable()
        elif action == "disable":
            gripper.disable()
        else:
            raise ValueError(f"未知动作 {action}")

        # 驱动已回读确认，直接查看快照。
        print(f"{action} 后回读 {gripper.state}", flush=True)
    finally:
        gripper.close()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("action", choices=("read", "enable", "disable"))
    parser.add_argument("--execute", action="store_true", help="连接真机执行所选操作")
    args = parser.parse_args(argv)
    if not args.execute:
        print(f"预览 {args.action}，未连接设备。加 --execute 才会执行。")
        return 0
    try:
        probe(args.action)
    except (OSError, RuntimeError, ValueError) as exc:
        print(f"测试中止，{exc}。未重发指令。", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
