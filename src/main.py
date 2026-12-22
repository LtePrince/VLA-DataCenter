"""兼容已有的 uvicorn src.main:app 启动命令。"""

from vla_datacenter.api.app import create_app

app = create_app()
