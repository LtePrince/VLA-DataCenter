from typing import Annotated

from fastapi import APIRouter, Depends, HTTPException, Request, Response
from pydantic import Field, field_validator

from vla_datacenter.api.dependencies import get_motion_manager
from vla_datacenter.api.validation import NO_STORE, validate, validate_post
from vla_datacenter.drivers.arm.home import HomeAngles, HomeConflict, HomeSnapshot
from vla_datacenter.runtime.home import HomeUnavailable
from vla_datacenter.runtime.motion_manager import MotionManager
from vla_datacenter.runtime.resources import Conflict

router = APIRouter(prefix="/api/collection", tags=["数据采集"])
_Motion = Annotated[MotionManager, Depends(get_motion_manager)]


class HomeUpdate(HomeAngles):
    revision: str = Field(pattern=r"^[0-9a-f]{64}$")
    confirmed: bool

    @field_validator("confirmed")
    @classmethod
    def require_confirmation(cls, value: bool) -> bool:
        if not value:
            raise ValueError("需要操作员明确确认")
        return value


@router.get("/home", summary="读取双臂共享的 HOME 与途经点")
def home(request: Request, response: Response, motion: _Motion) -> HomeSnapshot:
    validate(request)
    response.headers.update(NO_STORE)
    try:
        return motion.get_home()
    except HomeUnavailable as exc:
        raise HTTPException(503, str(exc), headers=NO_STORE) from exc


@router.post(
    "/home",
    summary="人工设置 HOME 与途经点，不触发运动",
    dependencies=[Depends(validate_post)],
)
def set_home(response: Response, body: HomeUpdate, motion: _Motion) -> HomeSnapshot:
    response.headers.update(NO_STORE)
    try:
        return motion.set_home(body, body.revision)
    except (Conflict, HomeConflict) as exc:
        raise HTTPException(409, str(exc), headers=NO_STORE) from exc
    except HomeUnavailable as exc:
        raise HTTPException(503, str(exc), headers=NO_STORE) from exc
