from typing import Annotated, Literal

from fastapi import APIRouter, Depends, HTTPException, Request, Response
from fastapi.responses import StreamingResponse
from pydantic import BaseModel, ConfigDict, Field, field_validator

from vla_datacenter.api.dependencies import (
    get_camera_manager,
    get_collection_manager,
    get_motion_manager,
    get_resource_manager,
)
from vla_datacenter.api.validation import NO_STORE, validate, validate_post
from vla_datacenter.drivers.arm.control import ArmBusy
from vla_datacenter.runtime.cameras import CameraManager
from vla_datacenter.runtime.collection import CollectionManager
from vla_datacenter.runtime.motion_manager import MotionManager
from vla_datacenter.runtime.resources import Conflict, ResourceManager
from vla_datacenter.runtime.status import collection_status

router = APIRouter(prefix="/api/collection", tags=["数据采集"])
_Cameras = Annotated[CameraManager, Depends(get_camera_manager)]
_Collection = Annotated[CollectionManager, Depends(get_collection_manager)]
_Motion = Annotated[MotionManager, Depends(get_motion_manager)]
Action = Literal[
    "start",
    "stop",
    "return_home",
    "shadow_on",
    "shadow_off",
    "preview_on",
    "preview_off",
]


class Command(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)
    session: str | None = Field(min_length=1, max_length=128)
    confirmed: bool
    revision: str | None = Field(default=None, pattern=r"^[0-9a-f]{64}$")
    resume_shadow: bool = False

    @field_validator("resume_shadow")
    @classmethod
    def confirm_resume(cls, value: bool) -> bool:
        if not value:
            raise ValueError("仅影子模式内回 HOME 传入 resume_shadow=true")
        return value


@router.get("/state", summary="读取采集、影子、双臂锁与相机状态")
def state(
    request: Request,
    response: Response,
    collection: _Collection,
    motion: _Motion,
    cameras: _Cameras,
    resources: Annotated[ResourceManager, Depends(get_resource_manager)],
):
    """sdk_auto_motion_mode 为双臂采集连接共用的 SDK 配置，查询不连接设备。"""
    validate(request)
    response.headers.update(NO_STORE)
    return collection_status(collection, motion, cameras, resources)


@router.post(
    "/actions/{action}",
    dependencies=[Depends(validate_post)],
    summary="提交单次动作，执行进度由状态接口返回",
    status_code=202,
)
def submit(
    action: Action,
    body: Command,
    response: Response,
    collection: _Collection,
    motion: _Motion,
    cameras: _Cameras,
):
    response.headers.update(NO_STORE)
    try:
        if (action == "return_home") != (body.revision is not None):
            raise Conflict("HOME 版本参数不符合要求")
        if body.resume_shadow and action != "return_home":
            raise Conflict("只有回 HOME 可请求恢复影子模式")
        match action:
            case "start":
                collection.start(session=body.session)
            case "stop":
                collection.stop(session=body.session, confirmed=body.confirmed)
            case "shadow_on":
                motion.start_shadow(session=body.session, confirmed=body.confirmed)
            case "shadow_off":
                motion.stop_shadow(session=body.session, confirmed=body.confirmed)
            case "return_home":
                motion.return_home(
                    session=body.session,
                    confirmed=body.confirmed,
                    revision=body.revision,
                    resume_shadow=body.resume_shadow,
                )
            case "preview_on" | "preview_off":
                cameras.set_preview(action == "preview_on", session=body.session)
    except (Conflict, ArmBusy) as exc:
        raise HTTPException(409, str(exc), headers=NO_STORE) from exc
    except RuntimeError as exc:
        raise HTTPException(503, str(exc), headers=NO_STORE) from exc
    except OSError as exc:
        raise HTTPException(503, "设备或采集目录不可用", headers=NO_STORE) from exc
    return {"accepted": True}


@router.get("/cameras/{camera}", summary="查看已开启的相机预览")
def preview(
    camera: Literal["wrist", "gemini", "depth"], request: Request, cameras: _Cameras
):
    validate(request)
    if not cameras.status()["gemini" if camera == "depth" else camera]:
        raise HTTPException(503, "相机画面未就绪", headers=NO_STORE)
    return StreamingResponse(
        cameras.mjpeg(camera),
        media_type="multipart/x-mixed-replace; boundary=frame",
        headers=NO_STORE,
    )
