"""现场单次诊断。直接运行不会发送，只有 --execute 才会打开左臂。"""

import argparse
import sys

from vla_datacenter.configs import get_arms
from vla_datacenter.runtime.arm import probe_left_mit
from vla_datacenter.utils.control_lock import ArmBusy


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="关闭 SDK 自动切换，显式请求一次左臂 MIT 并观察 150 ms。",
        allow_abbrev=False,
    )
    parser.add_argument(
        "--execute", action="store_true", help="已支撑左臂并备好急停，执行真机测试"
    )
    args = parser.parse_args(argv)
    try:
        config = get_arms()["left"]
        print(
            f"左臂 {config.channel} / {config.firmware_version} / {config.sdk_profile}"
        )
        print("只请求模式，不发保持目标。机械臂可能下坠，退出后不会恢复模式。")
        if not args.execute:
            print("未连接设备。现场确认安全后才可添加 --execute。")
            return 0
        report = probe_left_mit()
    except KeyboardInterrupt:
        return 130
    except (RuntimeError, ValueError, OSError) as exc:
        print(f"诊断中止，{exc}", file=sys.stderr)
        return 3 if isinstance(exc, ArmBusy) else 1

    print(f"请求前 {report.before}，SDK 自动切换已关闭")
    print(f"TX 0x151  {report.request.hex(' ').upper()}  × 1")
    for delay_ms, data in report.feedback:
        print(f"RX 0x2A1  {data.hex(' ').upper()}  +{delay_ms:.3f} ms")
    print(f"150 ms 内共 {len(report.feedback)} 帧，{report.result}")
    return 0 if report.result == "收到 MOVE_MIT" else 1


if __name__ == "__main__":
    raise SystemExit(main())
