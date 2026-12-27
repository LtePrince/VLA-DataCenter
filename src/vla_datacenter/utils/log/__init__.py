"""统一日志接口。导入时不访问设备、不启动线程、不创建文件。

    from vla_datacenter.utils.log import logger

    logger.info("开始张开", device="左夹爪", state=gripper.state)
    logger.state("左夹爪", gripper.state)
    logger.error("串口读取超时", device="左夹爪")

只有 logger.state 按设备限频，其他事件随调用输出到标准错误。
"""

from vla_datacenter.configs.log import LogConfig

from .logger import Logger, configure_logging, get_logger, logger, shutdown_logging

__all__ = [
    "LogConfig",
    "Logger",
    "configure_logging",
    "get_logger",
    "logger",
    "shutdown_logging",
]
