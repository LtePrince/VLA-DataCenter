"""替换 pySerial，离线检查串口的生命周期和单次收发。"""

import sys
import time
from concurrent.futures import ThreadPoolExecutor
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from vla_datacenter.utils.communication import SerialConfig, SerialLink, serial_link
from vla_datacenter.utils.protocol import ST3215Protocol


@pytest.fixture
def serial_factory(monkeypatch):
    port = Mock(is_open=False, in_waiting=0)
    port.open.side_effect = lambda: setattr(port, "is_open", True)
    port.close.side_effect = lambda: setattr(port, "is_open", False)
    factory = Mock(return_value=port)
    monkeypatch.setitem(sys.modules, "serial", SimpleNamespace(Serial=factory))
    return factory


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("port", ""),
        ("baudrate", 0),
        ("bytesize", 9),
        ("parity", "X"),
        ("stopbits", 3),
        ("timeout", -1),
        ("timeout", float("nan")),
        ("write_timeout", float("inf")),
        ("write_timeout", -1),
        ("exclusive", 1),
    ],
)
def test_invalid_config(field, value):
    with pytest.raises(ValueError):
        SerialConfig(**{"port": "sim", field: value})


def test_construction_without_pyserial(monkeypatch):
    monkeypatch.setitem(sys.modules, "serial", None)
    link = SerialLink(SerialConfig("sim"))
    assert not link.is_open
    link.close()


def test_default_serial_timeouts(serial_factory):
    with SerialLink(SerialConfig("sim")):
        options = serial_factory.call_args.kwargs
        assert options["timeout"] == 0.010
        assert options["write_timeout"] == 0.010


def test_open_applies_config_once_and_close_is_idempotent(serial_factory):
    options = dict(
        baudrate=115200,
        bytesize=7,
        parity="E",
        stopbits=2,
        timeout=0.25,
        write_timeout=0.5,
        exclusive=False,
    )
    link = SerialLink(SerialConfig("sim", **options))
    assert not link.is_open
    serial_factory.assert_not_called()
    link.open()
    port = serial_factory.return_value
    assert link.is_open and port.port == "sim"
    assert link.fileno() == port.fileno.return_value
    assert port.dtr is False and port.rts is False
    with pytest.raises(RuntimeError):
        link.open()
    serial_factory.assert_called_once_with(port=None, **options)
    port.open.assert_called_once_with()
    link.close()
    link.close()
    assert not link.is_open
    port.close.assert_called_once_with()


def test_failed_open_closes_port(serial_factory):
    port = serial_factory.return_value
    port.open.side_effect = OSError("设备被占用")
    link = SerialLink(SerialConfig("sim"))
    with pytest.raises(OSError):
        link.open()
    port.close.assert_called_once_with()
    assert not link.is_open
    port.open.side_effect = lambda: setattr(port, "is_open", True)
    with link:
        assert link.is_open


def test_context_closes_on_failure_and_rejects_late_io(serial_factory):
    link = SerialLink(SerialConfig("sim"))
    with pytest.raises(ValueError, match="中断"):
        with link as opened:
            assert opened is link and link.is_open
            raise ValueError("中断")
    serial_factory.return_value.close.assert_called_once_with()
    with pytest.raises(RuntimeError):
        link.read(1)
    with pytest.raises(RuntimeError):
        link.write(b"x")
    with pytest.raises(RuntimeError):
        _ = link.in_waiting
    with pytest.raises(RuntimeError):
        link.reset_input_buffer()
    with pytest.raises(RuntimeError):
        link.fileno()


def test_single_read_can_be_short_and_buffer_reset_is_explicit(serial_factory):
    port = serial_factory.return_value
    port.in_waiting = 2
    port.read.side_effect = [b"ab", b""]
    port.write.return_value = 3
    with SerialLink(SerialConfig("sim")) as link:
        assert link.in_waiting == 2
        assert link.read(4) == b"ab"
        port.read.assert_called_once_with(4)
        assert link.read(4) == b""
        assert link.write(b"abc") == 3
        port.write.assert_called_once_with(b"abc")
        port.reset_input_buffer.assert_not_called()
        link.reset_input_buffer()
        port.reset_input_buffer.assert_called_once_with()


def test_short_write_never_retries(serial_factory):
    port = serial_factory.return_value
    port.write.return_value = 1
    with SerialLink(SerialConfig("sim")) as link:
        with pytest.raises(OSError):
            link.write(b"abc")
    port.write.assert_called_once_with(b"abc")


@pytest.mark.parametrize("size", [-1, 1.5, True])
def test_invalid_sizes_do_not_consume_input(serial_factory, size):
    with SerialLink(SerialConfig("sim")) as link:
        with pytest.raises(ValueError):
            link.read(size)
        with pytest.raises(ValueError):
            link.read_exactly(size, time.monotonic() + 1)
    serial_factory.return_value.read.assert_not_called()


@pytest.fixture
def clock(monkeypatch):
    clock = Mock()
    clock.monotonic.return_value = 10.0
    monkeypatch.setattr(serial_link, "time", clock)
    return clock.monotonic


def test_read_exactly_shares_one_deadline(serial_factory, clock):
    port = serial_factory.return_value
    port.timeout = 0.5
    calls = []
    fragments = iter((b"a", b"bc", b"d"))

    def read(size):
        calls.append((size, port.timeout))
        clock.return_value += 0.001
        return next(fragments)

    port.read.side_effect = read
    with SerialLink(SerialConfig("sim", timeout=0.5)) as link:
        assert link.read_exactly(4, 10.006) == b"abcd"
        assert [length for length, _ in calls] == [4, 3, 1]
        assert [timeout for _, timeout in calls] == pytest.approx([0.006, 0.005, 0.004])
        assert port.timeout == 0.5


def test_expired_and_empty_reads_do_not_touch_port(serial_factory, clock):
    with SerialLink(SerialConfig("sim")) as link:
        assert link.read_exactly(0, 10.1) == b""
        with pytest.raises(TimeoutError):
            link.read_exactly(1, 9.9)
        with pytest.raises(ValueError):
            link.read_exactly(1, float("nan"))
    serial_factory.return_value.read.assert_not_called()


@pytest.mark.parametrize("result", [b"", b"b", OSError("断开")])
def test_exact_read_failure_restores_timeout(serial_factory, clock, result):
    port = serial_factory.return_value
    port.timeout = 0

    def read(size):
        if size == 2:
            return b"a"
        clock.return_value = 10.01
        if isinstance(result, OSError):
            raise result
        return result

    port.read.side_effect = read
    with SerialLink(SerialConfig("sim", timeout=0)) as link:
        expected = OSError if isinstance(result, OSError) else TimeoutError
        with pytest.raises(expected):
            link.read_exactly(2, 10.006)
        assert port.timeout == 0
        assert port.read.call_count == 2


def test_transaction_excludes_other_reader_and_allows_nested_io(serial_factory):
    port = serial_factory.return_value
    port.write.side_effect = len
    port.read.side_effect = [bytes.fromhex("ff ff 07 04 00 c8 00 2c"), b"z"]
    with SerialLink(SerialConfig("sim")) as link, ThreadPoolExecutor(1) as pool:
        with link.transaction():
            future = pool.submit(link.read_exactly, 1, time.monotonic() + 0.02)
            assert isinstance(future.exception(timeout=1), TimeoutError)
            port.read.assert_not_called()
            assert ST3215Protocol(link).read_registers(7, 48, 2) == b"\xc8\x00"
        assert pool.submit(link.read, 1).result(timeout=1) == b"z"
