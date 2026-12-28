"""将当前服务生命周期内的运行环境按职责注入路由。"""

from typing import Annotated

from fastapi import Depends, Request

from vla_datacenter.runtime import Runtime
from vla_datacenter.runtime.arm import ArmManager
from vla_datacenter.runtime.cameras import CameraManager
from vla_datacenter.runtime.collection import CollectionManager
from vla_datacenter.runtime.data import DataManager
from vla_datacenter.runtime.gripper_manager import GripperManager
from vla_datacenter.runtime.motion_manager import MotionManager
from vla_datacenter.runtime.resources import ResourceManager


async def get_runtime(request: Request) -> Runtime:
    return request.state.runtime


_Runtime = Annotated[Runtime, Depends(get_runtime)]


async def get_arm_manager(runtime: _Runtime) -> ArmManager:
    return runtime.arm_manager


async def get_camera_manager(runtime: _Runtime) -> CameraManager:
    return runtime.camera_manager


async def get_gripper_manager(runtime: _Runtime) -> GripperManager:
    return runtime.gripper_manager


async def get_collection_manager(runtime: _Runtime) -> CollectionManager:
    return runtime.collection_manager


async def get_data_manager(runtime: _Runtime) -> DataManager:
    return runtime.data_manager


async def get_motion_manager(runtime: _Runtime) -> MotionManager:
    return runtime.motion_manager


async def get_resource_manager(runtime: _Runtime) -> ResourceManager:
    return runtime.resource_manager


ArmDep = Annotated[ArmManager, Depends(get_arm_manager)]
GripperDep = Annotated[GripperManager, Depends(get_gripper_manager)]
CameraDep = Annotated[CameraManager, Depends(get_camera_manager)]
CollectionDep = Annotated[CollectionManager, Depends(get_collection_manager)]
DataDep = Annotated[DataManager, Depends(get_data_manager)]
MotionDep = Annotated[MotionManager, Depends(get_motion_manager)]
ResourceDep = Annotated[ResourceManager, Depends(get_resource_manager)]
