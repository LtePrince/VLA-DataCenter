from fastapi import FastAPI

from vla_datacenter import __version__
from vla_datacenter.api import health, joints


def create_app() -> FastAPI:
    app = FastAPI(
        title="VLA-DataCenter",
        description="机器人示范数据服务。设备控制由独立 CLI 进程管理。",
        version=__version__,
    )
    app.include_router(health.router)
    app.include_router(joints.router)
    return app
