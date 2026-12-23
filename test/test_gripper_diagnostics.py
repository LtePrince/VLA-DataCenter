"""通过模拟 ST3215 寄存器验证跟随故障的现场读数和停机行为。"""

import re

import pytest
from test_gripper_2080 import _check_release
from test_gripper_2080 import opening_station as opening_station
from test_gripper_cadence import _step
from test_gripper_cadence import following as following
from test_gripper_shadow import rig as rig
from test_st3215_feedback import _read


def _diagnose(station, pair):
    current = _read(station.link.reg)
    station.robot.msg.value = 54  # 无故障时此控制帧会写入闭合目标。
    with pytest.raises(RuntimeError, match="^左夹爪") as fault:
        _step(station, pair, 40)
    assert any(str(current) in note for note in fault.value.__notes__)
    assert not pair.ready and station.link.commands == [2699]
    station.robot.move_gripper_deg.assert_not_called()
    _check_release(station.link)
    return str(fault.value)


@pytest.mark.parametrize(
    ("address", "raw", "name", "readings"),
    [
        (48, 201, "限矩", {201, 200}),
        (62, 97, "电压", {9.7, 10, 13}),
        (62, 132, "电压", {13.2, 10, 13}),
        (63, 57, "温度", {57, 55}),
        (31, 17, "零点偏移", {17, 0}),
        (9, 1922, "舵机限位", {1922, 4095, 1921, 2722}),
        (11, 2721, "舵机限位", {0, 2721, 1921, 2722}),
        (56, 1699, "实测位置", {1699, 1700, 2702}),
        (56, 2703, "实测位置", {2703, 1700, 2702}),
        (56, 2723, "实测位置", {2723, 1700, 2702}),
    ],
)
def test_follower_diagnostic_reports_measurement_and_limits(
    following, address, raw, name, readings
):
    station, pair = following
    if address in (62, 63):
        station.link.reg[address] = raw
    else:
        station.link.set_word(address, raw)
    message = _diagnose(station, pair)
    assert name in message
    assert readings <= {float(n) for n in re.findall(r"\d+(?:\.\d+)?", message)}


def test_same_frame_reports_all_failures(following):
    station, pair = following
    station.link.reg[62] = 98
    station.link.reg[63] = 55
    message = _diagnose(station, pair)
    assert "电压" in message and "9.8" in message
    assert "温度" in message and "55" in message


def test_servo_temperature_register_stops_on_first_bad_sample(following):
    station, pair = following
    station.link.reg[63] = 36
    for _ in range(52):
        _step(station, pair)
    station.link.reg[63] = 60
    with pytest.raises(RuntimeError, match="左夹爪温度 60°C") as fault:
        _step(station, pair)
    notes = " ".join(fault.value.__notes__)
    assert "temperature=60" in notes and "上次温度 36°C" in notes
    assert notes.count("/36/200") == 50 and "-20/36/200" in notes
    assert "上次限矩 200" in notes
    _check_release(station.link)


@pytest.mark.parametrize(("voltage", "temperature"), [(100, 1), (130, 54)])
def test_valid_calibration_boundaries_allow_tracking(following, voltage, temperature):
    station, pair = following
    station.link.reg[62] = voltage
    station.link.reg[63] = temperature
    station.link.set_word(9, 1921)
    station.link.set_word(11, 2722)
    station.robot.msg.value = 54
    assert _step(station, pair, 40)["command_count"] == 2667
    assert pair.ready
