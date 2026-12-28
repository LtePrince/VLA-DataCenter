"""双臂 HOME 预设点和本机配置路径。"""

import os
from pathlib import Path

from vla_datacenter.types.home import HomePoint

# umi/amper 的 stellar/oversea/home_versions.json，第 55–58 行。
CAMDOWN = HomePoint(
    name="camdown_20261202",
    label="相机朝下 HOME",
    home_deg=[-90.0, -63.85, 0.0, 110.23, 0.0, 0.0, 8.62],
    via_deg=[-90.0, -72.08, 0.0, 109.45, 0.0, 0.0, 17.64],
)


def home_path() -> Path:
    configured = os.getenv("VLA_HOME_FILE")
    if configured:
        return Path(configured).expanduser()
    return Path.home() / ".config" / "vla-datacenter" / "home.json"
