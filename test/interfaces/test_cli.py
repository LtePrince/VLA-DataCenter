import json
import os
import subprocess
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import uvicorn

from vla_datacenter import __version__
from vla_datacenter.cli.main import main
from vla_datacenter.runtime.arm import endpoint as arm


def test_module_entrypoint():
    result = subprocess.run(
        [sys.executable, "-m", "vla_datacenter", "--version"],
        check=True,
        capture_output=True,
        text=True,
    )
    assert result.stdout.strip() == __version__


@pytest.mark.parametrize("threads", [None, "3"])
def test_serve_uses_application_factory(monkeypatch, threads):
    calls = []
    monkeypatch.setattr(os, "environ", os.environ.copy())
    if threads is None:
        monkeypatch.delenv("OPENCV_FOR_THREADS_NUM", raising=False)
    else:
        monkeypatch.setenv("OPENCV_FOR_THREADS_NUM", threads)
    monkeypatch.setattr(uvicorn, "run", lambda app, **kw: calls.append((app, kw)))
    assert main(["serve"]) == 0
    assert os.environ["OPENCV_FOR_THREADS_NUM"] == (threads or "1")
    assert calls == [
        (
            "vla_datacenter.api.app:create_app",
            dict(factory=True, host="127.0.0.1", port=8000, reload=False),
        )
    ]


@pytest.fixture
def arm_commands(monkeypatch):
    commands = SimpleNamespace(
        check=Mock(return_value=(0.0,) * 7),
        hold=Mock(return_value=(0.0,) * 7),
    )
    monkeypatch.setattr(arm, "check_control", commands.check)
    monkeypatch.setattr(arm, "hold_current", commands.hold)
    return commands


@pytest.mark.parametrize(("side", "profile"), [("left", "v121"), ("right", "v111")])
def test_arm_side_uses_configured_channel_and_profile(
    side, profile, arm_commands, monkeypatch, capsys
):
    channel = f"sim_{side}"
    config = SimpleNamespace(channel=channel, sdk_profile=profile)
    monkeypatch.setattr(
        "vla_datacenter.runtime.resources.get_arms", lambda: {side: config}
    )
    assert main(["arm", "check", "--side", side]) == 0
    arm_commands.check.assert_called_once_with(channel, profile)
    assert json.loads(capsys.readouterr().out)["channel"] == channel

    args = ["arm", "hold", "--side", side, "--execute", "--duration", "0.5"]
    assert main(args) == 0
    arm_commands.hold.assert_called_once_with(channel, profile, 0.5)
    assert json.loads(capsys.readouterr().out)["channel"] == channel


@pytest.mark.parametrize(
    "args",
    [
        ["check", "--side", "left", "--channel", "can0", "--firmware", "v121"],
        ["check", "--side", "right", "--firmware", "v111"],
        ["check", "--side", "both"],
        ["check", "--channel", "can0"],
        ["check", "--firmware", "v121"],
        ["hold", "--side", "left"],
        ["hold", "--side", "right", "--exec"],
        ["hold", "--side", "left", "--firmware", "v121", "--execute"],
    ],
)
def test_arm_rejects_ambiguous_or_incomplete_args(args, arm_commands):
    with pytest.raises(SystemExit) as error:
        main(["arm", *args])
    assert error.value.code == 2
    arm_commands.check.assert_not_called()
    arm_commands.hold.assert_not_called()


def test_side_config_failure_never_falls_back(arm_commands, monkeypatch, capsys):
    monkeypatch.setattr(
        "vla_datacenter.runtime.resources.get_arms",
        Mock(side_effect=ValueError("配置无效")),
    )
    assert main(["arm", "hold", "--side", "left", "--execute"]) == 1
    assert "配置无效" in capsys.readouterr().err
    arm_commands.hold.assert_not_called()
