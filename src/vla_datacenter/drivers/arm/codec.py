"""检查 NERO 标准数据帧并按单臂配置创建独立解析器。"""

from typing import get_args

from vla_datacenter.configs import SDKProfile


def is_standard_frame(frame, length: int) -> bool:
    """校验经典 CAN 数据帧格式和载荷长度。方向、ID 和时效由各协议检查。"""
    return (
        not frame.is_extended_id
        and not frame.is_remote_frame
        and not frame.is_error_frame
        and not frame.is_fd
        and frame.dlc == len(frame.data) == length
    )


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
