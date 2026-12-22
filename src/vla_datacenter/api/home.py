import json

from fastapi import APIRouter, Depends, HTTPException, Request, Response
from pydantic import Field, field_validator

from vla_datacenter.drivers.arm.home import HomeAngles, HomeConflict, HomeSnapshot
from vla_datacenter.runtime.home import HomeUnavailable, get_home

router = APIRouter(prefix="/api/collection", tags=["数据采集"])
_NO_STORE = {"Cache-Control": "no-store"}


class HomeUpdate(HomeAngles):
    revision: str = Field(pattern=r"^[0-9a-f]{64}$")
    confirmed: bool

    @field_validator("confirmed")
    @classmethod
    def require_confirmation(cls, value: bool) -> bool:
        if not value:
            raise ValueError("需要操作员明确确认")
        return value


def _validate(request: Request) -> None:
    origin = request.headers.get("origin")
    if (
        origin is not None and origin != f"{request.url.scheme}://{request.url.netloc}"
    ) or request.headers.get("sec-fetch-site") == "cross-site":
        raise HTTPException(403, "禁止跨源请求", headers=_NO_STORE)
    if request.query_params:
        raise HTTPException(400, "不接受查询参数", headers=_NO_STORE)


@router.get("/home", summary="读取双臂共享的 HOME 与途经点")
def home(request: Request, response: Response) -> HomeSnapshot:
    _validate(request)
    response.headers.update(_NO_STORE)
    try:
        return get_home()
    except HomeUnavailable as exc:
        raise HTTPException(503, str(exc), headers=_NO_STORE) from exc


async def _validate_post(request: Request) -> None:
    _validate(request)
    content_type = request.headers.get("content-type", "").split(";")[0]
    if content_type.strip().lower() != "application/json":
        raise HTTPException(415, "仅接受 JSON 请求", headers=_NO_STORE)
    # 避免 FastAPI 在 422 响应中回显 NaN 或溢出值，导致 JSON 序列化失败。
    try:
        json.dumps(await request.json(), allow_nan=False)
    except ValueError as exc:
        raise HTTPException(422, "角度必须为有限数", headers=_NO_STORE) from exc


@router.post(
    "/home",
    summary="人工设置 HOME 与途经点，不触发运动",
    dependencies=[Depends(_validate_post)],
)
def set_home(request: Request, response: Response, body: HomeUpdate) -> HomeSnapshot:
    response.headers.update(_NO_STORE)
    try:
        return request.app.state.collection.set_home(body, body.revision)
    except HomeConflict as exc:
        raise HTTPException(409, str(exc), headers=_NO_STORE) from exc
    except HomeUnavailable as exc:
        raise HTTPException(503, str(exc), headers=_NO_STORE) from exc
