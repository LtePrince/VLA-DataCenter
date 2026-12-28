from typing import Literal

from fastapi import APIRouter, Depends, HTTPException, Request, Response
from fastapi.responses import StreamingResponse
from pydantic import BaseModel, ConfigDict, Field, field_validator

from vla_datacenter.api.dependencies import (
    ArmDep,
    CameraDep,
    CollectionDep,
    MotionDep,
    ResourceDep,
)
from vla_datacenter.api.validation import NO_STORE, validate, validate_post
from vla_datacenter.drivers.arm.control import ArmBusy
from vla_datacenter.runtime.cameras import CAMERA_SOURCE
from vla_datacenter.runtime.resources import Conflict
from vla_datacenter.runtime.snapshot import SnapshotCamera, capture_snapshot
from vla_datacenter.runtime.status import collection_status
from vla_datacenter.types.data import ProductTag

router = APIRouter(prefix="/api/collection", tags=["数据采集"])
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
    product: ProductTag | None = None
    revision: str | None = Field(default=None, pattern=r"^[0-9a-f]{64}$")
    resume_shadow: bool = False

    @field_validator("product")
    @classmethod
    def require_product_object(cls, value: ProductTag | None) -> ProductTag:
        if value is None:
            raise ValueError("未选择商品时请省略 product 字段")
        return value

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
    collection: CollectionDep,
    motion: MotionDep,
    cameras: CameraDep,
    resources: ResourceDep,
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
    collection: CollectionDep,
    motion: MotionDep,
    cameras: CameraDep,
):
    response.headers.update(NO_STORE)
    try:
        if (action == "return_home") != (body.revision is not None):
            raise Conflict("HOME 版本参数不符合要求")
        if body.resume_shadow and action != "return_home":
            raise Conflict("只有回 HOME 可请求恢复影子模式")
        if body.product is not None and action != "start":
            raise Conflict("仅开始采集时可指定商品")
        match action:
            case "start":
                collection.start(session=body.session, product=body.product)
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
    camera: Literal["wrist", "wrist-full", "gemini", "depth"],
    request: Request,
    cameras: CameraDep,
):
    validate(request)
    if not cameras.status()[CAMERA_SOURCE[camera]]:
        raise HTTPException(503, "相机画面未就绪", headers=NO_STORE)
    return StreamingResponse(
        cameras.mjpeg(camera),
        media_type="multipart/x-mixed-replace; boundary=frame",
        headers=NO_STORE,
    )


@router.get(
    "/cameras/{camera}/snapshot",
    summary="下载当前镜头的新画面和双臂七轴反馈",
    response_class=Response,
    responses={200: {"content": {"application/zip": {}}}},
)
def snapshot(
    camera: SnapshotCamera, request: Request, cameras: CameraDep, arms: ArmDep
) -> Response:
    """腕部使用完整右侧鱼眼图。只被动监听 CAN，不开启设备或录制会话。"""
    validate(request)
    try:
        name, archive = capture_snapshot(camera, cameras, arms)
    except RuntimeError as exc:
        raise HTTPException(503, str(exc), headers=NO_STORE) from exc
    except (ImportError, ValueError, OSError) as exc:
        raise HTTPException(503, "快照图片或关节数据不可用", headers=NO_STORE) from exc
    return Response(
        archive,
        media_type="application/zip",
        headers={**NO_STORE, "Content-Disposition": f'attachment; filename="{name}"'},
    )
