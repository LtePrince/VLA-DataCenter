"""用模拟探针检查 SDK 模式诊断的路线、逐步确认和中止行为。"""

from itertools import permutations
from unittest.mock import Mock

import pytest

from . import probe_sdk_modes as cli

_MODES = ("can-mit", "can-j", "web-mit", "web-j")
_CASE = ["--case", "can-mit", "can-j"]


@pytest.mark.parametrize("start", _MODES)
@pytest.mark.parametrize("basic", [False, True])
def test_plan_covers_each_directed_change_once_and_returns_to_start(start, basic):
    steps = cli.plan(start, basic)
    expected = {
        (a, b)
        for a, b in permutations(_MODES, 2)
        if not basic
        or a.split("-")[0] == b.split("-")[0]
        or a.split("-")[1] == b.split("-")[1]
    }
    assert len(steps) == len(expected) and set(steps) == expected
    current = start
    for before, target in steps:
        assert before == current
        current = target
    assert current == start


@pytest.fixture
def probe(tmp_path, monkeypatch):
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setenv("STELLAR_LOCK_DIR", str(tmp_path))
    device = Mock(mode="can-mit", unchanged=False, steps=[])
    device.stationary.side_effect = lambda: device.mode
    device.confirm = Mock(return_value="y")
    monkeypatch.setattr("builtins.input", device.confirm)
    monkeypatch.setattr(cli, "NeroModeProbe", Mock(return_value=device))

    def transition(before, target, speed, *, hold_once=False, j1_mit=None):
        assert device.mode == before
        assert device.confirm.call_count == len(device.steps) + 1
        device.steps.append((before, target))
        if not device.unchanged:
            device.mode = target
        return {
            "before": before,
            "target": target,
            "actual": device.mode,
            "result": "unchanged" if device.unchanged else "matched",
            "arrived": not device.unchanged,
            "tx": "01010a0000000000",
            "frames": [(1.0, "0100010000000000")],
            "first_match_ms": None if device.unchanged else 1.0,
            "at_150ms": device.mode,
        }

    device.transition.side_effect = transition
    return device


@pytest.mark.parametrize("args", [[], ["--basic"], _CASE])
def test_preview_never_connects_or_prompts(probe, args):
    assert cli.main(args) == 0
    probe.open.assert_not_called()
    probe.confirm.assert_not_called()
    assert not probe.steps


@pytest.mark.parametrize("args", [["--exec"], ["--execute", "extra"]])
def test_invalid_arguments_rejected_before_open(probe, args):
    with pytest.raises(SystemExit) as error:
        cli.main(args)
    assert error.value.code == 2
    probe.open.assert_not_called()


@pytest.mark.parametrize("args, count", [([], 12), (["--basic"], 8), (_CASE, 1)])
def test_execute_confirms_each_step_without_extra_restoration(probe, args, count):
    expected = (
        [("can-mit", "can-j")]
        if args == _CASE
        else cli.plan(probe.mode, "--basic" in args)
    )
    assert cli.main(["--execute", *args]) == 0
    assert probe.steps == expected
    assert probe.confirm.call_count == len(probe.steps) == count
    probe.close.assert_called_once_with()


def test_declining_second_step_leaves_first_change_in_place(probe):
    probe.confirm.side_effect = ["y", "n"]
    first = cli.plan(probe.mode, False)[0]
    assert cli.main(["--execute"]) != 0
    assert probe.steps == [first] and probe.mode == first[1]
    probe.close.assert_called_once_with()


def test_unchanged_feedback_only_offers_other_cases_from_actual_state(probe):
    probe.unchanged = True
    assert cli.main(["--execute"]) != 0
    assert probe.steps == [
        ("can-mit", "can-j"),
        ("can-mit", "web-mit"),
        ("can-mit", "web-j"),
    ]
    probe.close.assert_called_once_with()


def test_case_requires_matching_start_without_positioning(probe):
    probe.mode = "web-j"
    assert cli.main(["--execute", *_CASE]) != 0
    assert not probe.steps
    probe.close.assert_called_once_with()


@pytest.mark.parametrize(
    "args",
    [[], ["--basic"], ["--case", "can-j", "web-mit"], ["--case", "web-j", "can-j"]],
)
def test_hold_once_requires_single_motion_change_to_can(probe, args):
    with pytest.raises(SystemExit) as error:
        cli.main(["--execute", "--hold-once", *args])
    assert error.value.code == 2
    probe.open.assert_not_called()


def test_hold_once_requires_explicit_confirmation(probe):
    args = ["--hold-once", *_CASE]
    assert cli.main(args) == 0
    probe.open.assert_not_called()
    probe.confirm.side_effect = ["n", "y"]
    assert cli.main(["--execute", *args]) == 1
    probe.transition.assert_not_called()
    probe.confirm.reset_mock()
    assert cli.main(["--execute", *args]) == 0
    assert "七轴原位目标" in probe.confirm.call_args.args[0]
    probe.transition.assert_called_once_with(
        "can-mit", "can-j", 10, hold_once=True, j1_mit=None
    )


@pytest.mark.parametrize("variant", ["direct", "explicit", "auto"])
def test_single_j1_case_is_left_only_and_requires_can_j(probe, variant):
    args = ["--j1-mit", variant]
    assert cli.main(args) == 0
    probe.open.assert_not_called()
    for extra in (["--side", "right"], ["--hold-once"], _CASE, ["--basic"]):
        with pytest.raises(SystemExit):
            cli.main(["--execute", *args, *extra])
        probe.open.assert_not_called()
    assert cli.main(["--execute", *args]) == 1
    probe.confirm.assert_not_called()
    probe.transition.assert_not_called()
    probe.mode = "can-j"
    assert cli.main(["--execute", *args]) == 0
    assert "J1" in probe.confirm.call_args.args[0]
    probe.transition.assert_called_once_with(
        "can-j", "can-mit", 10, hold_once=False, j1_mit=variant
    )


def test_web_j1_direct_requires_web_j_and_never_switches_source(probe):
    args = ["--execute", "--j1-source", "web"]
    for extra in (
        [],
        ["--j1-mit", "explicit"],
        ["--j1-mit", "auto"],
        ["--j1-mit", "direct", "--side", "right"],
    ):
        with pytest.raises(SystemExit):
            cli.main([*args, *extra])
        probe.open.assert_not_called()
    args += ["--j1-mit", "direct"]
    probe.mode = "can-j"
    assert cli.main(args) == 1
    probe.transition.assert_not_called()
    probe.mode = "web-j"
    assert cli.main(args) == 0
    probe.transition.assert_called_once_with(
        "web-j", "web-mit", 10, hold_once=False, j1_mit="direct"
    )


@pytest.mark.parametrize(
    "change_ms, end_ms, result, early",
    [
        (80, 2000, "matched", "can-j"),
        (350, 2000, "matched", "can-mit"),
        (80, 500, "rollback", "can-j"),
        (1990, 2000, "unstable", "can-mit"),
    ],
)
def test_feedback_window(change_ms, end_ms, result, early):
    from vla_datacenter.drivers.arm.sdk_mode_probe import _summarize

    frames = [
        (ms, "0100010000000000" if change_ms <= ms <= end_ms else "0100060000000000")
        for ms in range(5, 2001, 5)
    ]
    report = _summarize("can-mit", "can-j", frames)
    assert report["at_150ms"] == early
    assert report["first_match_ms"] == change_ms
    assert report["result"] == result


def test_unarrived_joint_mode_records_match_and_stops(probe, tmp_path):
    import json

    original = probe.transition.side_effect

    def unsettled(*args, **kwargs):
        return dict(original(*args, **kwargs), arrived=False)

    probe.transition.side_effect = unsettled
    assert cli.main(["--execute"]) == 1
    assert probe.steps == [("can-mit", "can-j")]
    (path,) = tmp_path.rglob("*.jsonl")
    events = [json.loads(line) for line in path.read_text().splitlines()]
    assert events[-2]["actual"] == "can-j"
    assert events[-2]["arrived"] is False
    assert events[-1]["matched"] == 1
    assert len(events[-1]["remaining"]) == 11
