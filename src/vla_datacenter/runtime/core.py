"""装配单进程运行环境。构造时只读取配置，不持有设备或启动线程。"""

import os
from collections.abc import Callable
from pathlib import Path
from typing import Self

from vla_datacenter.configs.data import recordings_dir
from vla_datacenter.runtime.arm import ArmManager
from vla_datacenter.runtime.calibration.archive import Archive
from vla_datacenter.runtime.calibration.hardware import Hardware
from vla_datacenter.runtime.calibration.manager import CalibrationManager
from vla_datacenter.runtime.camera import CameraHub, CameraManager
from vla_datacenter.runtime.collection import CollectionManager
from vla_datacenter.runtime.data import DataManager
from vla_datacenter.runtime.gripper import GripperManager
from vla_datacenter.runtime.motion import MotionManager, MotionPair
from vla_datacenter.runtime.motion.home_config import get_home
from vla_datacenter.runtime.resources import ResourceManager
from vla_datacenter.utils.storage import Storage


class Runtime:
    def __init__(
        self,
        *,
        cameras: CameraHub | None = None,
        pair_factory: Callable[[], MotionPair] | None = None,
    ):
        self.resource_manager = ResourceManager()
        self.arm_manager = ArmManager(self.resource_manager)
        self.gripper_manager = GripperManager(self.resource_manager)
        self.camera_manager = CameraManager(self.resource_manager, cameras)
        root = Path(
            os.getenv(
                "VLA_CALIBRATION_DIR", str(recordings_dir().parent / "calibrations")
            )
        ).expanduser()
        self.pose_calibration = CalibrationManager(
            self.resource_manager,
            Hardware(self.arm_manager, self.gripper_manager, self.camera_manager),
            Archive(root),
        )
        self.collection_manager = CollectionManager(
            self.resource_manager,
            self.arm_manager,
            self.camera_manager,
            get_home=get_home,
        )
        self.data_manager = DataManager(
            Storage(recordings_dir()), self.collection_manager.status
        )
        self.motion_manager = MotionManager(
            self.resource_manager,
            self.arm_manager,
            self.gripper_manager,
            self.collection_manager,
            self.data_manager,
            pair_factory,
        )

    def close(self) -> None:
        with self.resource_manager.shutdown():
            self.motion_manager.request_stop()
            self.pose_calibration.stop_event.set()
            self.collection_manager.interrupt("服务退出，采集中断")
        self.gripper_manager.calibration.close()
        self.motion_manager.join()
        self.pose_calibration.join()
        self.collection_manager.join()
        self.camera_manager.close()

    def __enter__(self) -> Self:
        return self

    def __exit__(self, *_exc) -> None:
        self.close()
