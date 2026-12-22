from fastapi import APIRouter

router = APIRouter(tags=["服务状态"])


@router.get("/health", summary="检查服务是否运行")
async def health() -> dict[str, str]:
    """仅检查当前 API 进程，不查询采集服务或设备。"""
    return {"status": "ok"}
