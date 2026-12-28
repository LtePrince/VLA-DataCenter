"""设置页左夹爪标定接口。仅接受服务端当前任务的标定结果。"""

from typing import Literal

from fastapi import APIRouter, Depends, HTTPException, Request, Response
from pydantic import BaseModel, ConfigDict, Field

from vla_datacenter.api.dependencies import GripperDep
from vla_datacenter.api.validation import NO_STORE, validate, validate_post
from vla_datacenter.runtime.resources import Conflict

router = APIRouter(prefix="/api/gripper/calibration", tags=["夹爪标定"])


class StartCalibration(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)
    confirmed: bool


class CalibrationAction(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)
    job_id: str = Field(pattern=r"^[a-f0-9]{32}$")


@router.get("", summary="读取当前配置和标定进度，不打开串口")
def status(request: Request, response: Response, grippers: GripperDep):
    validate(request)
    response.headers.update(NO_STORE)
    return grippers.calibration.status()


@router.post(
    "/start",
    dependencies=[Depends(validate_post)],
    status_code=202,
    summary="人工确认后启动空爪自动标定",
)
def start(body: StartCalibration, response: Response, grippers: GripperDep):
    response.headers.update(NO_STORE)
    try:
        return grippers.calibration.start(confirmed=body.confirmed)
    except Conflict as exc:
        raise HTTPException(409, str(exc), headers=NO_STORE) from exc
    except RuntimeError as exc:
        raise HTTPException(503, "无法启动夹爪标定", headers=NO_STORE) from exc


@router.post(
    "/speed",
    dependencies=[Depends(validate_post)],
    status_code=202,
    summary="空爪测量闭合时间，校正并保存速度上限",
)
def speed(body: StartCalibration, response: Response, grippers: GripperDep):
    response.headers.update(NO_STORE)
    try:
        return grippers.calibration.start(confirmed=body.confirmed, kind="speed")
    except Conflict as exc:
        raise HTTPException(409, str(exc), headers=NO_STORE) from exc
    except RuntimeError as exc:
        raise HTTPException(503, "无法启动速度校正", headers=NO_STORE) from exc


@router.post(
    "/{action}",
    dependencies=[Depends(validate_post)],
    summary="停止寻端、保存标定结果或放弃预览",
)
def submit(
    action: Literal["cancel", "save", "discard"],
    body: CalibrationAction,
    response: Response,
    grippers: GripperDep,
):
    response.headers.update(NO_STORE)
    calibration = grippers.calibration
    try:
        if action == "cancel":
            response.status_code = 202
            return calibration.cancel(body.job_id)
        if action == "discard":
            return calibration.discard(body.job_id)
        return calibration.save(body.job_id)
    except Conflict as exc:
        raise HTTPException(409, str(exc), headers=NO_STORE) from exc
    except (OSError, ValueError, RuntimeError) as exc:
        raise HTTPException(
            503, "未确认标定保存成功，请检查配置文件及权限并刷新", headers=NO_STORE
        ) from exc
