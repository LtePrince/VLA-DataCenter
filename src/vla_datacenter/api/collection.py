from typing import Literal

from fastapi import APIRouter, Depends, HTTPException, Request, Response
from fastapi.responses import StreamingResponse
from pydantic import BaseModel, ConfigDict, Field, field_validator

from vla_datacenter.api.home import _NO_STORE, _validate, _validate_post
from vla_datacenter.drivers.arm.control import ArmBusy
from vla_datacenter.runtime.collection import Conflict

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
    revision: str | None = Field(default=None, pattern=r"^[0-9a-f]{64}$")
    resume_shadow: bool = False

    @field_validator("resume_shadow")
    @classmethod
    def confirm_resume(cls, value: bool) -> bool:
        if not value:
            raise ValueError("仅影子模式内回 HOME 传入 resume_shadow=true")
        return value


@router.get("/state", summary="读取采集、影子、双臂锁与相机状态")
def state(request: Request, response: Response):
    """sdk_auto_motion_mode 为双臂采集连接共用的 SDK 配置，查询不连接设备。"""
    _validate(request)
    response.headers.update(_NO_STORE)
    return request.app.state.collection.state()


@router.post(
    "/actions/{action}",
    dependencies=[Depends(_validate_post)],
    summary="提交单次动作，执行进度由状态接口返回",
    status_code=202,
)
def submit(action: Action, body: Command, request: Request, response: Response):
    response.headers.update(_NO_STORE)
    try:
        request.app.state.collection.action(action, **body.model_dump())
    except (Conflict, ArmBusy) as exc:
        raise HTTPException(409, str(exc), headers=_NO_STORE) from exc
    except RuntimeError as exc:
        raise HTTPException(503, str(exc), headers=_NO_STORE) from exc
    except OSError as exc:
        raise HTTPException(503, "设备或采集目录不可用", headers=_NO_STORE) from exc
    return {"accepted": True}


@router.get("/cameras/{camera}", summary="查看已开启的相机预览")
def preview(camera: Literal["wrist", "gemini", "depth"], request: Request):
    _validate(request)
    cameras = request.app.state.collection.cameras
    if not cameras.status()["gemini" if camera == "depth" else camera]:
        raise HTTPException(503, "相机画面未就绪", headers=_NO_STORE)
    return StreamingResponse(
        cameras.mjpeg(camera),
        media_type="multipart/x-mixed-replace; boundary=frame",
        headers=_NO_STORE,
    )
