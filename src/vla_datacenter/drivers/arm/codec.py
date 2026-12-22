"""按单臂配置创建独立的 CAN 反馈解析器，不建立设备连接。"""

from vla_datacenter.configs import SDKProfile


def create_parser(sdk_profile: SDKProfile):
    from pyAgxArm.utiles.fps import FPSManager

    if sdk_profile == "v111":
        from pyAgxArm.protocols.can_protocol.drivers.nero.versions.v111 import Parser
    elif sdk_profile == "v112":
        from pyAgxArm.protocols.can_protocol.drivers.nero.versions.v112 import Parser
    else:
        raise ValueError(f"未知的 NERO 驱动配置 {sdk_profile}")
    return Parser(FPSManager())
