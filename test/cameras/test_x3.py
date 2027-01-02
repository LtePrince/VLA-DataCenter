"""合成 Annex B 包经 PyAV 和相机读取端解码，不打开设备或启动桥接程序。"""

import socket
from fractions import Fraction
from hashlib import sha256
from types import SimpleNamespace

import pytest

from vla_datacenter.inputs.cameras import x3, x3_h264

av = pytest.importorskip("av")
np = pytest.importorskip("numpy")
pytest.importorskip("cv2")

_START = b"\0\0\0\1"
_TEST_PPS = bytes.fromhex("68ce3880")  # 单切片、CAVLC，无加权预测


def _ue(value):
    code = bin(value + 1)[2:]
    return "0" * (len(code) - 1) + code


def _pack(bits):
    bits += "0" * (-len(bits) % 8)
    return int(bits, 2).to_bytes(len(bits) // 8, "big")


def _sample(i):
    """与实测 SPS 的 9 位序号、9 位 POC 匹配的可解码 I/P 序列。"""
    n = i % 16
    # 右镜头中心写一个 PCM 宏块，以亮度区分帧，以色度区分关键帧组。
    skip = 22 * 90 + 64
    pixels = bytes([32 + 11 * n]) * 256 + bytes([60 + 9 * (i // 16)]) * 64
    pixels += bytes([137]) * 64
    if not n:
        # 90×45 个宏块，其余用帧内 DC 预测。PCM 右侧和下方的
        # coeff_token 需使用相邻 PCM 块对应的 CAVLC 表。
        header = _ue(0) + _ue(2) + _ue(0) + "0" * 9 + _ue(0) + "0" * 9 + "001"
        dc = _ue(3) + "111"
        adjacent = _ue(3) + "11" + "000011"
        body = _pack(header + dc * skip + _ue(25)) + pixels
        body += _pack(adjacent + dc * 88 + adjacent + dc * (4049 - skip - 90) + "1")
        return _START + _START.join((x3_h264._SPS, _TEST_PPS, b"\x65" + body))
    header = f"111{n:09b}{2 * n:09b}0001" + _ue(skip) + _ue(30)
    tail = _pack(_ue(4050 - skip - 1) + "1")
    return _START + b"\x41" + _pack(header) + pixels + tail


def _stamp(i):
    # 非等间隔，确保不会用帧号和名义帧率推算时间。
    return 1_800_000_000_000_000_000 + i * 33_000_000 + i**2, 1234 + i * 1001 // 30


def _wire(i, data, fmt=1):
    h, d = _stamp(i)
    return x3._HEADER.pack(len(data), fmt, d, h) + data


@pytest.fixture
def camera():
    cam = x3.X3Camera()
    cam._link, peer = socket.socketpair()
    try:
        yield cam, peer
    finally:
        cam.close()
        peer.close()


@pytest.fixture
def known_pps(monkeypatch):
    # 原始视频未保留。只在测试内放行合成 PPS，SPS、切片检查和解码照常执行。
    monkeypatch.setattr(x3_h264, "_PPS_SHA256", sha256(_TEST_PPS).hexdigest())


def test_parameter_sets_match_verified_original_and_trace_headers_rewrite():
    assert sha256(x3_h264._SPS).hexdigest() == (
        "3228592b4c1a15c50181ea925b5cf24a3bf44560df20acd8bd26ee77a9152ab1"
    )
    assert sha256(x3_h264._LOW_DELAY_SPS).hexdigest() == (
        "70cb46dd28e82835b4ada5d485d1097db542acc73c0fcb9b5794dbc2032e2351"
    )
    assert x3_h264.LowDelayH264().prepare(_sample(0), 0) is None


def _reference(data):
    decoder = av.CodecContext.create("h264", "r")
    decoder.thread_count = 1
    frames = []
    for raw in data:
        frames.extend(decoder.decode(av.Packet(raw)))
    frames.extend(decoder.decode(None))
    return [
        x3._wrist(f.to_ndarray(format="bgr24"), *_stamp(i))
        for i, f in enumerate(frames)
    ]


def test_same_packet_including_first_and_repeated_idrs(camera, known_pps):
    cam, peer = camera
    data = [_sample(i) for i in range(35)]
    data[16] = data[16].replace(_START, b"\0\0\1")
    expected = _reference(data)
    assert len(expected) == len(data)
    assert len({o.streams[0].data for o in expected}) == len(data)
    for i, raw in enumerate(data):
        # 本次只送一包，read 返回前不会有下一包。
        peer.sendall(_wire(i, raw))
        assert cam.read(1) == expected[i]
    assert not cam._decoder._stamps
    assert cam.read(0.01) is None


def test_original_buffering_keeps_true_source_time(camera):
    cam, peer = camera
    data = [_sample(i) for i in range(24)]
    ref = _reference(data)
    # 同一数据使用未登记的 PPS，保留解析器的 1 包和解码器的 6 包等待。
    peer.sendall(b"".join(_wire(i, v) for i, v in enumerate(data[:7])))
    assert cam.read(0.02) is None
    for i in range(7, len(data)):
        peer.sendall(_wire(i, data[i]))
        assert cam.read(1) == ref[i - 7]


def test_switch_to_regular_decoder_on_new_sps(camera, known_pps):
    cam, peer = camera
    peer.sendall(_wire(0, _sample(0)))
    assert cam.read(1).received_ns == _stamp(0)[0]
    changed = _sample(0).replace(x3_h264._SPS, x3_h264._LOW_DELAY_SPS)
    peer.sendall(_wire(1, changed))
    assert cam.read(0.01) is None
    peer.sendall(_wire(2, _sample(1)))
    assert cam.read(1).received_ns == _stamp(1)[0]
    assert cam._decoder._fast is None


@pytest.mark.parametrize(("encoder", "fmt"), [("libx264", 1), ("libx265", 2)])
def test_reordered_video_uses_frame_pts(camera, encoder, fmt):
    if encoder not in av.codecs_available:
        pytest.skip(f"缺少 {encoder} 编码器")
    cam, peer = camera
    enc = av.CodecContext.create(encoder, "w")
    enc.width, enc.height = 128, 64
    enc.pix_fmt, enc.time_base = "yuv420p", Fraction(1, 30)
    enc.thread_count = 1
    params = "bframes=2:b-adapt=0:scenecut=0:keyint=24"
    if fmt == 2:
        params += ":pools=none:frame-threads=1:log-level=error"
    enc.options = {encoder[3:] + "-params": params}
    packets = []
    for i in range(18):
        frame = av.VideoFrame.from_ndarray(
            np.full((64, 128, 3), 10 * i, dtype=np.uint8), format="bgr24"
        )
        frame.pts = i
        packets.extend(enc.encode(frame))
    packets.extend(enc.encode(None))
    source = {packet.pts: i for i, packet in enumerate(packets)}
    assert any(j != i for j, i in source.items())
    peer.sendall(b"".join(_wire(i, bytes(p), fmt) for i, p in enumerate(packets)))
    for displayed in range(12):
        out = cam.read(1)
        h, d = _stamp(source[displayed])
        assert out.received_ns == h
        assert out.streams[0].device_ns == out.full_view.device_ns == d * 1_000_000


@pytest.mark.parametrize(
    ("payload", "elapsed", "error"),
    [
        (_sample(1), 0, "时间"),
        (_sample(1), 67, "时间"),
        (_sample(2), 33, "顺序"),
        (_sample(1)[8:], 33, "分包"),
        (_sample(1) + _sample(2), 33, "合包"),
        (_sample(1)[:6], 33, "切片头"),
        (_START + b"\x41" + _pack("10101" + "0" * 18), 33, "单切片"),  # B
    ],
)
def test_stop_on_unsafe_input(known_pps, payload, elapsed, error):
    gate = x3_h264.LowDelayH264()
    gate.prepare(_sample(0), 100)
    with pytest.raises(RuntimeError, match=error):
        gate.prepare(payload, 100 + elapsed)


def test_repeated_and_out_of_order_slices(known_pps):
    gate = x3_h264.LowDelayH264()
    gate.prepare(_sample(0), 100)
    gate.prepare(_sample(1), 133)
    with pytest.raises(RuntimeError, match="顺序"):
        gate.prepare(_sample(1), 166)


def test_corrupt_data_does_not_yield_a_frame(camera, known_pps):
    cam, peer = camera
    peer.sendall(_wire(0, _sample(0)))
    cam.read(1)
    peer.sendall(_wire(1, _sample(1)[:60]))  # PCM 宏块被截断
    with pytest.raises((av.error.FFmpegError, RuntimeError)):
        cam.read(1)


def test_decoder_reset_after_close(camera, known_pps):
    cam, peer = camera
    peer.sendall(_wire(24, _sample(0)) + _wire(25, _sample(1))[:9])
    assert cam.read(1).received_ns == _stamp(24)[0]
    peer.sendall(_wire(25, _sample(1))[9:])
    assert cam.read(1).received_ns == _stamp(25)[0]
    peer.sendall(_wire(26, _sample(2))[:9])
    assert cam.read(0.01) is None
    cam.close()
    cam._link, other = socket.socketpair()
    with other:
        other.sendall(_wire(0, _sample(0)))
        assert cam.read(1).received_ns == _stamp(0)[0]
        other.sendall(_wire(1, _sample(1), fmt=2))
        with pytest.raises(RuntimeError, match="编码发生变化"):
            cam.read(1)


def _fake_decoder(cam, decode):
    cam._decoder = x3._Decoder(2)
    cam._decoder._codec = SimpleNamespace(
        parse=lambda data: [av.Packet(data)], decode=decode
    )


def test_multiple_outputs_are_read_one_at_a_time(camera):
    cam, peer = camera
    frames = [av.VideoFrame(128, 64, "yuv420p") for _ in range(2)]
    for i, frame in enumerate(frames):
        frame.pts = i
    _fake_decoder(cam, lambda p: frames if p.pts == 1 else [])
    peer.sendall(_wire(0, b"a", 2) + _wire(1, b"b", 2))
    assert cam.read(1).received_ns == _stamp(0)[0]
    assert cam.read(0).received_ns == _stamp(1)[0]


@pytest.mark.parametrize(("pts", "corrupt"), [(None, False), (82, False), (0, True)])
def test_no_guessing_unknown_or_corrupt_timestamps(camera, pts, corrupt):
    cam, peer = camera
    _fake_decoder(cam, lambda p: [SimpleNamespace(pts=pts, is_corrupt=corrupt)])
    peer.sendall(_wire(0, b"x", 2))
    with pytest.raises(RuntimeError, match="无法追溯"):
        cam.read(1)


def test_pending_timestamp_map_has_a_limit(camera):
    cam, peer = camera
    _fake_decoder(cam, lambda p: [])
    peer.sendall(b"".join(_wire(i, b"x", 2) for i in range(40)))
    with pytest.raises(RuntimeError, match="积压"):
        cam.read(1)
