from collections.abc import Callable
from contextlib import asynccontextmanager

from fastapi import FastAPI
from starlette.concurrency import run_in_threadpool

from vla_datacenter import __version__
from vla_datacenter.api import (
    arm_mode,
    calibration,
    collection,
    data,
    gripper,
    health,
    home,
    joints,
    replay,
)
from vla_datacenter.runtime import Runtime


def create_app(*, runtime_factory: Callable[[], Runtime] = Runtime) -> FastAPI:
    @asynccontextmanager
    async def lifespan(_app: FastAPI):
        runtime = runtime_factory()
        try:
            yield {"runtime": runtime}
        finally:
            await run_in_threadpool(runtime.close)

    app = FastAPI(
        title="VLA-DataCenter",
        description="机器人示范数据服务。只在收到明确的操作请求后启动设备。",
        version=__version__,
        lifespan=lifespan,
    )
    app.include_router(health.router)
    app.include_router(home.router)
    app.include_router(joints.router)
    app.include_router(arm_mode.router)
    app.include_router(gripper.router)
    app.include_router(collection.router)
    app.include_router(data.router)
    app.include_router(replay.router)
    app.include_router(calibration.router)
    return app
