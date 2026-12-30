"""标定入口。请求不接受自定义轨迹、关节角度或文件系统路径。"""

from typing import Literal

from fastapi import APIRouter, Depends, HTTPException, Request, Response
from pydantic import BaseModel, ConfigDict, Field

from vla_datacenter.api.validation import NO_STORE, validate, validate_post
from vla_datacenter.runtime.calibration.archive import IMAGES
from vla_datacenter.runtime.calibration.plan import TARGETS
from vla_datacenter.runtime.resources import Conflict

router = APIRouter(prefix="/api/calibration", tags=["标定采集"])


class Command(BaseModel):
    model_config = ConfigDict(strict=True, extra="forbid", allow_inf_nan=False)
    action: Literal["auto", "home", "stop", "preview_on", "preview_off"]
    revision: str | None = Field(default=None, max_length=80)
    dwell: float = Field(default=3, ge=1, le=15)
    confirmed: bool = False
    job_id: str | None = Field(default=None, max_length=64)


def service(request: Request):
    return request.state.runtime.pose_calibration


@router.get("/state", dependencies=[Depends(validate)])
@router.get("/active", dependencies=[Depends(validate)])
def state(request: Request, response: Response, manager=Depends(service)):
    response.headers.update(NO_STORE)
    try:
        return manager.status(request.url.path.endswith("/state"))
    except (ValueError, RuntimeError, OSError) as exc:
        raise HTTPException(503, "无法读取标定条件或 HOME 配置") from exc


@router.post("/actions", dependencies=[Depends(validate_post)])
def actions(body: Command, response: Response, manager=Depends(service)):
    response.headers.update(NO_STORE)
    try:
        if body.action == "stop":
            return manager.stop(body.job_id)
        if body.action in ("preview_on", "preview_off"):
            manager.device.preview(body.action == "preview_on")
            return manager.status()
        if not body.confirmed or not body.revision:
            raise HTTPException(422, "请确认现场条件与 HOME 版本")
        return manager.start(body.action, body.dwell, body.revision)
    except Conflict as exc:
        raise HTTPException(409, str(exc)) from exc
    except (ValueError, RuntimeError, OSError) as exc:
        raise HTTPException(503, "标定操作未确认，请刷新状态") from exc


@router.get("/history", dependencies=[Depends(validate)])
def history(response: Response, manager=Depends(service)):
    response.headers.update(NO_STORE)
    return manager.store.history(manager.resources.motion_task)


@router.get("/preview/{image}", dependencies=[Depends(validate)])
def preview(image: Literal["wrist", "color", "depth"], manager=Depends(service)):
    try:
        return Response(
            manager.device.image(image), media_type="image/jpeg", headers=NO_STORE
        )
    except (RuntimeError, FileNotFoundError, KeyError) as exc:
        raise HTTPException(404, "预览未就绪") from exc


@router.get("/reference/{pose}", dependencies=[Depends(validate)])
def reference(pose: str, manager=Depends(service)):
    if pose not in TARGETS:
        raise HTTPException(404)
    try:
        return Response(
            manager.device.reference(pose), media_type="image/jpeg", headers=NO_STORE
        )
    except OSError as exc:
        raise HTTPException(404) from exc


@router.get("/history/{job_id}/{pose}/{image}", dependencies=[Depends(validate)])
def image_file(
    job_id: str,
    pose: str,
    image: Literal["wrist", "color", "depth", "raw"],
    manager=Depends(service),
):
    try:
        data = manager.store.file(job_id, pose, IMAGES[image])
        return Response(
            data,
            media_type="image/png" if image == "raw" else "image/jpeg",
            headers=NO_STORE,
        )
    except OSError as exc:
        raise HTTPException(404) from exc


@router.get("/history/{job_id}/download", dependencies=[Depends(validate)])
def download(job_id: str, manager=Depends(service)):
    if manager.resources.motion_task == job_id:
        raise HTTPException(409, "请等待任务结束")
    try:
        data = manager.store.download(job_id)
        return Response(
            data,
            media_type="application/zip",
            headers={
                **NO_STORE,
                "Content-Disposition": f'attachment; filename="{job_id}.zip"',
            },
        )
    except (OSError, ValueError) as exc:
        raise HTTPException(404, "记录不存在或不完整") from exc
