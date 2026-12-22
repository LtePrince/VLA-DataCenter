import subprocess
import sys

import uvicorn

from vla_datacenter import __version__
from vla_datacenter.cli.main import main


def test_module_entrypoint():
    result = subprocess.run(
        [sys.executable, "-m", "vla_datacenter", "--version"],
        check=True,
        capture_output=True,
        text=True,
    )
    assert result.stdout.strip() == __version__


def test_serve_uses_application_factory(monkeypatch):
    calls = []
    monkeypatch.setattr(uvicorn, "run", lambda app, **kw: calls.append((app, kw)))
    assert main(["serve"]) == 0
    assert calls == [
        (
            "vla_datacenter.api.app:create_app",
            dict(factory=True, host="127.0.0.1", port=8000, reload=False),
        )
    ]
