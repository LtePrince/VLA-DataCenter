"""按单臂配置创建独立的 CAN 反馈解析器，不建立设备连接。"""

from typing import get_args

from vla_datacenter.configs import SDKProfile


def create_parser(sdk_profile: SDKProfile):
    from pyAgxArm import AgxArmFactory, ArmModel, create_agx_arm_config
    from pyAgxArm.utiles.fps import FPSManager

    if sdk_profile not in get_args(SDKProfile):
        raise ValueError(f"未知的 NERO 驱动配置 {sdk_profile}")
    # v120/v121 从 v112 继承解析器。仅查询驱动类，避免创建控制实例。
    config = create_agx_arm_config(robot=ArmModel.NERO, firmeware_version=sdk_profile)
    try:
        driver = AgxArmFactory.load_class(config)
    except KeyError as exc:
        raise ImportError(f"pyAgxArm 缺少 NERO {sdk_profile} 驱动") from exc
    return driver._Parser(FPSManager())
