"""录制和数据管理共用同一个采集根目录。"""

import os
from pathlib import Path


def recordings_dir() -> Path:
    return Path(
        os.environ.get("VLA_DATA_DIR", "~/.local/share/vla-datacenter/recordings")
    ).expanduser()
