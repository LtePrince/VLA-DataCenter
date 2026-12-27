"""NERO 真机模式矩阵。默认只预览，每次切换前从终端确认。"""

import argparse
import json
import sys
from datetime import datetime
from pathlib import Path

from vla_datacenter.configs import get_arms
from vla_datacenter.drivers.arm import ArmBusy, ArmNotReady
from vla_datacenter.drivers.arm.sdk_mode_probe import (
    MODES,
    STILL_SPEED_RAD_S,
    NeroModeProbe,
    validate_hold_case,
)

_RESULTS = {
    "matched": "模式匹配",
    "unchanged": "模式未变",
    "partial": "其他组合",
    "rollback": "匹配后回退",
    "unstable": "反馈中断或不稳定",
}
_J1_ACTION = {
    "direct": "只发送 J1 实测原位 MIT 目标（不发 0x151）",
    "explicit": "先发送 0x151 再发送 J1 实测原位 MIT 目标",
    "auto": "开启 SDK 自动切换，调用一次 J1 原位 move_mit（0x151 后接 0x15A）",
}


def plan(start: str, basic: bool) -> list[tuple[str, str]]:
    """沿四种状态构成的方形正反各走一圈，完整测试还包含两条对角线的往返。"""
    source, motion = start.split("-")
    other_source = "web" if source == "can" else "can"
    other_motion = "mit" if motion == "j" else "j"
    a = start
    b = f"{source}-{other_motion}"
    c = f"{other_source}-{other_motion}"
    d = f"{other_source}-{motion}"
    route = [a, b, c, d, a, d, c, b, a]
    if not basic:
        route = [a, b, c, d, a, d, c, b, d, b, a, c, a]
    return list(zip(route, route[1:]))


def _show(report: dict):
    frames = report["frames"]
    delay = report["first_match_ms"]
    first = "未观察到" if delay is None else f"{delay:.2f} ms"
    arrived = "已到位" if report["arrived"] else "未到位"
    mode = f"0x151 {report['tx']}" if report["tx"] else "无模式帧"
    print(f"  TX {mode}  RX 0x2A1 共 {len(frames)} 帧，末帧 {frames[-1][1]}")
    if report.get("hold_tx"):
        tx = report["hold_tx"]
        if report.get("j1_mit"):
            print(f"  TX J1 0x15A {tx[0]['data']}")
        print(
            f"  原位目标 {len(tx)} 帧，发送时间 +{tx[0]['ms']:.3f} 至 "
            f"+{tx[-1]['ms']:.3f} ms，采样最大偏移 {report['max_drift_deg']:.3f}°"
        )
    print(
        f"  首次匹配 {first}，150 ms 末帧 {report['at_150ms'] or '无'}，"
        f"2 s 末帧 {report['actual']}（{arrived}），{_RESULTS[report['result']]}"
    )


def _run(arm, args, log) -> int:
    current = arm.stationary()
    if args.case and args.case[0] != current:
        raise ArmNotReady(
            f"实测 {current} 与指定起点 {args.case[0]} 不符，未发送控制指令"
        )
    remaining = [tuple(args.case)] if args.case else plan(current, args.basic)
    total = len(remaining)
    passed = 0
    stopped = False
    log("plan", initial=current, steps=remaining)
    print(f"实测 {current}，共 {total} 项。每步输入 y 后发送，其他输入结束。")
    try:
        while remaining:
            # 若模式未变，按实测起点优先尝试剩余的单字段切换。
            order = remaining if remaining[0][0] == current else plan(current, False)
            step = next(
                (pair for pair in order if pair[0] == current and pair in remaining),
                None,
            )
            if step is None:
                print(f"从当前实测 {current} 已无其他未测方向。")
                break
            before, target = step
            number = total - len(remaining) + 1
            action = "切换并发送一组七轴原位目标" if args.hold_once else "切换"
            if args.j1_mit:
                action = _J1_ACTION[args.j1_mit]
            prompt = f"[{number}/{total}] {before} → {target} 确认{action} [y/N] "
            if input(prompt).strip().lower() != "y":
                stopped = True
                break
            log("attempt", before=before, target=target)
            try:
                report = arm.transition(
                    before,
                    target,
                    args.speed,
                    hold_once=args.hold_once,
                    j1_mit=args.j1_mit,
                )
            except (Exception, KeyboardInterrupt) as exc:
                log("interrupted", reason=str(exc), partial=arm.partial_report)
                raise
            log("transition", **report)
            remaining.remove(step)
            _show(report)
            current = report["actual"]
            if report["result"] == "matched":
                passed += 1
            if current.endswith("-j") and not report["arrived"]:
                print("MOVE_J 未到位，保留模式判定并停止后续测试。")
                stopped = True
                break
            if report["result"] in ("unstable", "rollback", "partial"):
                print("反馈异常或出现非预期组合，停止后续测试。")
                stopped = True
                break
    finally:
        tested = total - len(remaining)
        print(f"已完成 {tested}/{total}，模式匹配 {passed}，未测 {len(remaining)}。")
        if remaining:
            print("未测方向 " + "、".join(f"{a}→{b}" for a, b in remaining))
        log("summary", completed=tested, matched=passed, remaining=remaining)
    return 0 if not stopped and passed == total else 1


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument(
        "--side", choices=("left", "right"), default="left", help="默认左臂"
    )
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--basic", action="store_true", help="只测单字段变化的 8 个方向")
    group.add_argument(
        "--j1-mit",
        choices=_J1_ACTION,
        help="左臂 J1 原位 MIT。direct 直发，explicit 显式切换，auto 由 SDK 自动切换",
    )
    group.add_argument(
        "--case",
        nargs=2,
        choices=MODES,
        metavar=("FROM", "TO"),
        help="只测指定方向，可用 can-j、can-mit、web-j、web-mit",
    )
    parser.add_argument(
        "--j1-source",
        choices=("can", "web"),
        help="J1 直发所需的起始控制来源，默认 can。web 仍经 CAN 发送，不操作网页",
    )
    parser.add_argument(
        "--speed", type=int, default=10, help="随模式写入的速度比例，默认 10%%"
    )
    parser.add_argument(
        "--hold-once",
        action="store_true",
        help="仅配合 --case，切换至 CAN 的 J 或 MIT 后立即发一组七轴原位目标",
    )
    parser.add_argument("--execute", action="store_true", help="连接真机并逐步确认")
    args = parser.parse_args(argv)
    if args.j1_source and args.j1_mit != "direct":
        parser.error("--j1-source 仅与 --j1-mit direct 搭配")
    if args.j1_mit:
        if args.side != "left" or args.hold_once:
            parser.error("--j1-mit 仅用于左臂单关节，不能搭配 --hold-once")
        source = args.j1_source or "can"
        args.case = [f"{source}-j", f"{source}-mit"]
    if args.case and args.case[0] == args.case[1]:
        parser.error("起点和目标不能相同")
    if args.hold_once:
        if not args.case:
            parser.error("--hold-once 需要 --case 指定单次切换")
        try:
            validate_hold_case(*args.case)
        except ValueError as exc:
            parser.error(str(exc))
    if not 1 <= args.speed <= 100:
        parser.error("速度比例范围为 1 到 100")
    try:
        config = get_arms()[args.side]
        speed = None if args.j1_mit == "direct" else args.speed
        label = "无速度比例写入" if speed is None else f"速度比例 {speed}%"
        print(
            f"{args.side} / {config.channel} / 固件 {config.firmware_version}"
            f" / SDK {config.sdk_profile} / {label}"
        )
        print(f"诊断静止速度阈值 ±{STILL_SPEED_RAD_S} rad/s")
        if args.j1_source == "web":
            print("要求 WEB + J 已到位。外部 CAN 直发，不操作网页或切换来源。")
        if args.j1_mit:
            print(_J1_ACTION[args.j1_mit] + "。其他关节也可能移动或下坠。")
        elif args.hold_once:
            print("模式帧后立即发送一组七轴实测角度。不会持续持位，可能移动或下坠。")
        else:
            print("只切模式，不发送关节目标或使能指令。切换可能导致移动或下坠。")
        print(
            "请先停止其他控制，可靠支撑机械臂、清空运动范围并备好急停。"
            "中止不会自动回切或失能。"
        )
        if not args.execute:
            print("预览，不连接设备。实际执行以现场反馈为起点。")
            steps = [args.case] if args.case else plan("can-mit", args.basic)
            for number, (before, target) in enumerate(steps, 1):
                print(f"{number:2d}. {before} → {target}")
            return 0

        root = Path.home() / ".local/state/vla-datacenter/mode-probe"
        root.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
        path = root / f"{stamp}-{args.side}.jsonl"
        with path.open("x", encoding="utf-8") as out:
            print(f"测试记录 {path}", flush=True)

            def log(event, **fields):
                record = {
                    "time": datetime.now().astimezone().isoformat(),
                    "event": event,
                    **fields,
                }
                print(json.dumps(record, ensure_ascii=False), file=out, flush=True)

            log(
                "session",
                side=args.side,
                channel=config.channel,
                firmware=config.firmware_version,
                sdk=config.sdk_profile,
                speed_percent=speed,
                still_speed_rad_s=STILL_SPEED_RAD_S,
                hold_once=args.hold_once,
                j1_mit=args.j1_mit,
            )
            arm = NeroModeProbe(config.channel, firmware=config.sdk_profile)
            try:
                arm.open(manual_mode=False)
                arm.prepare(config.firmware_version)
                return _run(arm, args, log)
            except (Exception, KeyboardInterrupt) as exc:
                log("abort", reason=str(exc) or type(exc).__name__)
                raise
            finally:
                arm.close()
    except (KeyboardInterrupt, EOFError):
        print("已停止测试，请核对机械臂实际状态。", file=sys.stderr)
        return 130
    except (RuntimeError, ValueError, OSError, ImportError) as exc:
        print(f"测试中止，{exc}", file=sys.stderr)
        return 3 if isinstance(exc, ArmBusy) else 1


if __name__ == "__main__":
    raise SystemExit(main())
