"""12 月 29 日原始 X3 拍摄时的左臂实测角度，单位 °。"""

import math
from collections import deque

TARGETS = {
    "P1": (-130.539, -84.54, 5.973, 105.746, 21.598, 7.623, 57.048),
    "P3": (-58.931, -81.43, -10.092, 103.393, -24.228, -13.305, 49.817),
    "P2": (-90.334, -72.37, -2.399, 104.95, -4.133, -3.019, 42.001),
    "P4": (-90.13, -59.05, -0.548, 111.988, -0.339, -0.31, 9.334),
    "P5": (-90.126, -18.285, 3.044, 70.507, 1.449, -0.098, 9.32),
    "P6": (-97.976, 20.027, -5.059, 40.717, 24.894, 0, 9.277),
}
TOLERANCE = 1.0
SPAN = 0.05
HOME_TOLERANCE = 3.0
EXTRA_WAIT = 5.0


def differences(actual, target):
    if len(actual) != 7 or not all(map(math.isfinite, actual)):
        raise RuntimeError("左臂角度反馈不完整")
    return [round(a - b, 6) for a, b in zip(actual, target, strict=True)]


def deviation(actual, target):
    return max(map(abs, differences(actual, target)))


class Window:
    """所有测量必须同时满足位置与稳定条件。计时使用单调时钟。"""

    def __init__(self, goal):
        self.goal = goal
        self.samples = deque()

    def add(self, now, angles):
        delta = differences(angles, self.goal)
        axis = max(range(7), key=lambda i: abs(delta[i]))
        error = abs(delta[axis])
        if self.samples and now - self.samples[-1][0] > 0.15:
            raise RuntimeError("持位反馈间隔超过 150 ms")
        self.samples.append((now, angles))
        span = max(
            round(max(q) - min(q), 6) for q in zip(*(v for _, v in self.samples))
        )
        if error > TOLERANCE:
            self.samples.clear()
        elif span > SPAN:
            self.samples.clear()
            self.samples.append((now, angles))
        elapsed = now - self.samples[0][0] if self.samples else 0
        return elapsed, {"error_deg": error, "axis": axis + 1, "span_deg": span}
