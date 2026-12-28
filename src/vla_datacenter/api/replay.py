"""左臂关节与夹爪实机回放。只接受归档编号，不接收客户端的运动目标。"""

from fastapi import APIRouter, Depends, HTTPException, Request, Response
from pydantic import BaseModel, ConfigDict, Field

from vla_datacenter.api.dependencies import MotionDep
from vla_datacenter.api.validation import NO_STORE, validate, validate_post
from vla_datacenter.runtime.resources import Conflict
from vla_datacenter.utils.control_lock import ArmBusy

router = APIRouter(prefix="/api/replay", tags=["左臂回放"])


class ReplayStart(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)
    session_id: str = Field(pattern=r"^[0-9]{8}T[0-9]{6}Z-[0-9a-f]{10}$")
    confirmed: bool


class ReplayStop(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)
    job_id: str = Field(pattern=r"^[0-9a-f]{32}$")


@router.get("", summary="查询当前或上一次左臂回放")
def status(request: Request, response: Response, motion: MotionDep):
    validate(request)
    response.headers.update(NO_STORE)
    return motion.replay_status()


@router.post(
    "/start",
    dependencies=[Depends(validate_post)],
    status_code=202,
    summary="按 50 Hz 回放指定记录的左臂和左爪",
)
def start(body: ReplayStart, response: Response, motion: MotionDep):
    response.headers.update(NO_STORE)
    try:
        return motion.start_replay(body.session_id, confirmed=body.confirmed)
    except (Conflict, ArmBusy) as exc:
        raise HTTPException(409, str(exc), headers=NO_STORE) from exc
    except FileNotFoundError as exc:
        raise HTTPException(404, "采集记录或样本文件不存在", headers=NO_STORE) from exc
    except ValueError as exc:
        raise HTTPException(422, str(exc), headers=NO_STORE) from exc
    except (RuntimeError, OSError) as exc:
        raise HTTPException(
            503, "无法读取采集记录或启动左臂回放", headers=NO_STORE
        ) from exc


@router.post(
    "/stop",
    dependencies=[Depends(validate_post)],
    status_code=202,
    summary="停止指定的左臂回放任务",
)
def stop(body: ReplayStop, response: Response, motion: MotionDep):
    response.headers.update(NO_STORE)
    try:
        return motion.stop_replay(body.job_id)
    except Conflict as exc:
        raise HTTPException(409, str(exc), headers=NO_STORE) from exc
