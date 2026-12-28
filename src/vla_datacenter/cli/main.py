"""VLA-DataCenter 命令行入口。"""

import argparse
import json
import logging
import math
import os
import sys

from vla_datacenter import __version__
from vla_datacenter.drivers.arm import FIRMWARE
from vla_datacenter.runtime import Runtime
from vla_datacenter.runtime.arm import endpoint
from vla_datacenter.utils.control_lock import ArmBusy


def _duration(text: str) -> float:
    seconds = float(text)
    if not math.isfinite(seconds) or seconds < 0.2:
        raise argparse.ArgumentTypeError("保持时间需为至少 0.2 秒的有限值")
    return seconds


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="vla-datacenter", description="示范数据与设备管理"
    )
    parser.add_argument("--version", action="version", version=__version__)
    commands = parser.add_subparsers(dest="command", required=True)

    serve = commands.add_parser("serve", help="启动 FastAPI 服务，不连接设备")
    serve.add_argument("--host", default="127.0.0.1")
    serve.add_argument("--port", type=int, default=8000)
    serve.add_argument("--reload", action="store_true")

    control = commands.add_parser("arm", help="NERO 控制权检查与原位保持")
    actions = control.add_subparsers(dest="action", required=True)
    check = actions.add_parser(
        "check", help="获取协作锁并检查反馈，随后释放，不发运动指令"
    )
    hold = actions.add_parser(
        "hold",
        help="向已使能的机械臂发送 MOVE_MIT 原位保持指令",
        description=(
            "仅在已确认设备静止且无其他控制程序时执行。"
            "协作锁无法排除 zerog 等未用锁的程序。"
            "退出时停止发送并断开连接，不执行失能或急停。"
        ),
        allow_abbrev=False,
    )
    for action in (check, hold):
        target = action.add_mutually_exclusive_group(required=True)
        target.add_argument(
            "--side", choices=("left", "right"), help="读取对应臂的通道及驱动配置"
        )
        target.add_argument("--channel", help="手动指定 Linux SocketCAN 接口名")
        action.add_argument(
            "--firmware", choices=tuple(FIRMWARE), help="仅与 --channel 配对使用"
        )
    hold.add_argument(
        "--duration", type=_duration, default=1.0, help="发指令的秒数，默认 1"
    )
    hold.add_argument(
        "--execute", action="store_true", required=True, help="明确授权发送真机保持指令"
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.command == "serve":
        import uvicorn

        # 先于相机加载 OpenCV。预览已有独立工作线程，避免逐帧唤醒全核线程池。
        os.environ.setdefault("OPENCV_FOR_THREADS_NUM", "1")
        logging.basicConfig()
        logging.getLogger("vla_datacenter.runtime").setLevel(logging.INFO)
        uvicorn.run(
            "vla_datacenter.api.app:create_app",
            factory=True,
            host=args.host,
            port=args.port,
            reload=args.reload,
        )
        return 0

    if args.side and args.firmware:
        parser.error("--side 不能与 --firmware 混用")
    if args.channel is not None and args.firmware is None:
        parser.error("--channel 需要同时指定 --firmware")

    channel, firmware = args.channel, args.firmware
    try:
        checking = args.action == "check"
        if args.side:
            with Runtime() as runtime:
                arms = runtime.arm_manager
                channel = arms.configs[args.side].channel
                q = (
                    arms.check_control(args.side)
                    if checking
                    else arms.hold_current(args.side, args.duration)
                )
        elif checking:
            q = endpoint.check_control(channel, firmware)
        else:
            q = endpoint.hold_current(channel, firmware, args.duration)
        result = "control_checked" if checking else "hold_finished"
    except KeyboardInterrupt:
        return 130
    except (RuntimeError, ValueError, OSError) as exc:
        print(f"{channel or args.side} 操作失败，{exc}", file=sys.stderr)
        return 3 if isinstance(exc, ArmBusy) else 1

    print(json.dumps({"result": result, "channel": channel, "angles_rad": q}))
    return 0
