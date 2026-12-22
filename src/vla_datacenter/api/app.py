from contextlib import asynccontextmanager

from fastapi import FastAPI
from starlette.concurrency import run_in_threadpool

from vla_datacenter import __version__
from vla_datacenter.api import arm_mode, collection, health, home, joints
from vla_datacenter.runtime.collection import CollectionRuntime


@asynccontextmanager
async def _lifespan(app: FastAPI):
    try:
        yield
    finally:
        await run_in_threadpool(app.state.collection.close)


def create_app() -> FastAPI:
    app = FastAPI(
        title="VLA-DataCenter",
        description="机器人示范数据服务。只在收到明确的操作请求后启动设备。",
        version=__version__,
        lifespan=_lifespan,
    )
    app.state.collection = CollectionRuntime()
    app.include_router(health.router)
    app.include_router(home.router)
    app.include_router(joints.router)
    app.include_router(arm_mode.router)
    app.include_router(collection.router)
    return app
