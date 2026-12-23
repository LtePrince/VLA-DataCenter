"""控制与采集路由的共用请求检查。"""

import json

from fastapi import HTTPException, Request

NO_STORE = {"Cache-Control": "no-store"}


def validate_origin(request: Request) -> None:
    origin = request.headers.get("origin")
    if (
        origin is not None and origin != f"{request.url.scheme}://{request.url.netloc}"
    ) or request.headers.get("sec-fetch-site") == "cross-site":
        raise HTTPException(403, "禁止跨源请求", headers=NO_STORE)


def validate(request: Request) -> None:
    validate_origin(request)
    if request.query_params:
        raise HTTPException(400, "不接受查询参数", headers=NO_STORE)


async def validate_post(request: Request) -> None:
    validate(request)
    content_type = request.headers.get("content-type", "").split(";")[0]
    if content_type.strip().lower() != "application/json":
        raise HTTPException(415, "仅接受 JSON 请求", headers=NO_STORE)
    # 避免 FastAPI 在 422 响应中回显 NaN 或溢出值，导致 JSON 序列化失败。
    try:
        json.dumps(await request.json(), allow_nan=False)
    except ValueError as exc:
        raise HTTPException(422, "角度必须为有限数", headers=NO_STORE) from exc
