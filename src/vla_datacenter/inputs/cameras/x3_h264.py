"""仅为实测通过的 X3 1440×720 单切片 H.264 流解除重排等待。"""

import re
from hashlib import sha256
from itertools import islice

# 2027-01-02 实测的完整 SPS NAL（不含起始码）及其经 trace_headers
# 对照的副本。两者只在 VUI max_num_reorder_frames (6 → 0) 及末尾
# 对齐位上不同。max_num_ref_frames=1、max_dec_frame_buffering=6 不变。
# 精确匹配后替换完整 NAL，避免对陌生固件套用固定字节偏移。
_SPS = bytes.fromhex(
    "674d402a9a6402d02dd80b7010101400000fa40003a983a1"
    "800f420003d092ef2e343001e840007a125de5c3e11089cf"
)
_LOW_DELAY_SPS = bytes.fromhex(
    "674d402a9a6402d02dd80b7010101400000fa40003a983a1"
    "800f420003d092ef2e343001e840007a125de5c3e1108cf0"
)
_PPS_SHA256 = "b93548b426689e9e47d544ea905fd47fe7450d55d2c37c54691c81ab583d080d"
_START = re.compile(b"\x00\x00\x00?\x01")


def _slice_order(prefix: bytes, idr: bool) -> tuple[int, int]:
    """只读已匹配 SPS/PPS 下的切片头，两个序号字段均为 9 位。"""
    rbsp = prefix.replace(b"\x00\x00\x03", b"\x00\x00")
    bits = "".join(f"{byte:08b}" for byte in rbsp)
    pos = 0

    def read(n):
        nonlocal pos
        pos += n
        if pos > len(bits):
            raise RuntimeError("X3 H.264 切片头不完整")
        return int(bits[pos - n : pos], 2)

    def ue():
        zeros = bits.find("1", pos) - pos
        if not 0 <= zeros <= 16:
            raise RuntimeError("X3 H.264 切片头编码异常")
        return read(2 * zeros + 1) - 1

    first_mb, kind, pps_id = ue(), ue(), ue()
    if first_mb or pps_id or kind not in ((2, 7) if idr else (0, 5)):
        raise RuntimeError("X3 低延迟流要求单切片 IDR 或 P 帧")
    number = read(9)
    if idr:
        ue()  # idr_pic_id
    return number, read(9)


class LowDelayH264:
    """每次连接单独检查。返回 None 时从当前包开始使用常规解析器。"""

    def __init__(self):
        self._last: tuple[int, int, int] | None = None

    def prepare(self, data: bytes, device_ms: int) -> bytes | None:
        # 仅接受 SPS+PPS+IDR 或一个 P 切片。第四个起始码已足以否决。
        starts = list(islice(_START.finditer(data), 4))
        complete = (
            bool(starts)
            and starts[0].start() == 0
            and all(m.end() < len(data) for m in starts)
        )
        types = tuple(data[m.end()] & 31 for m in starts) if complete else ()
        idr = types == (7, 8, 5)
        if idr:
            begin, end = starts[0].end(), starts[1].start()
            pps = data[starts[1].end() : starts[2].start()]
            if data[begin:end] != _SPS or sha256(pps).hexdigest() != _PPS_SHA256:
                return None
        elif self._last is None:
            return None
        elif types != (1,):
            raise RuntimeError("X3 低延迟流分包或合包，无法确认画面来源")

        offset = starts[-1].end()
        if data[offset] & 0x80:
            raise RuntimeError("X3 H.264 NAL 头异常")
        number, poc = _slice_order(data[offset + 1 : offset + 17], idr)
        if self._last is not None:
            prev, prev_poc, ms = self._last
            if not 0 < device_ms - ms <= 50:
                raise RuntimeError("X3 低延迟流设备时间不连续")
            if not idr and (number, poc) != ((prev + 1) % 512, (prev_poc + 2) % 512):
                raise RuntimeError("X3 低延迟流帧序号或显示顺序异常")
        if idr and (number or poc):
            raise RuntimeError("X3 低延迟流关键帧序号异常")
        self._last = number, poc, device_ms
        if idr:
            return data[:begin] + _LOW_DELAY_SPS + data[end:]
        return data
