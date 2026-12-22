"""深捏诊断仅使用已有反馈，脱离录制会话，退出控制后才写日志。"""

import logging
from collections import deque
from dataclasses import dataclass

from vla_datacenter.drivers.gripper import MasterSample, ServoState

_log = logging.getLogger(__name__)


@dataclass(slots=True)
class _Grip:
    start: float
    end: float
    samples: int = 0
    contact: int = 0
    moving: int = 0
    steps: int = 0
    min_angle: float = 100
    max_age_ms: float = 0
    peak_load: int = 0
    peak_current: int = 0
    peak_limit: int = 0
    peak_temperature: int = 0
    position: int = 0
    goal: int = 0


class GripDiagnostics:
    def __init__(self):
        self._recent: deque[_Grip] = deque(maxlen=32)
        self._active = False

    def sample(
        self,
        now: float,
        master: MasterSample,
        state: ServoState,
        limit: int,
        goal: int,
        *,
        tightening: bool,
        age: float,
        contact: bool,
    ) -> None:
        if not self._active:
            self._recent.append(_Grip(now, now))
            self._active = True
        grip = self._recent[-1]
        grip.end = now
        grip.samples += 1
        grip.contact += contact
        grip.moving += bool(state.moving or state.speed)
        grip.steps += tightening
        grip.min_angle = min(grip.min_angle, master.angle_deg)
        grip.max_age_ms = max(grip.max_age_ms, age * 1000)
        if not state.load_reverse:
            grip.peak_load = max(grip.peak_load, state.load)
        grip.peak_current = max(grip.peak_current, abs(state.current))
        grip.peak_limit = max(grip.peak_limit, limit, state.torque)
        grip.peak_temperature = max(grip.peak_temperature, state.temperature)
        grip.position, grip.goal = state.position, goal

    def end_grip(self) -> None:
        self._active = False

    def flush(self) -> None:
        self.end_grip()
        while self._recent:
            g = self._recent.popleft()
            _log.info(
                "深捏 %.2f 秒，右爪最小 %.2f°，最大帧龄 %.1f ms，"
                "采样 %d 次，接触 %d 次，运动 %d 次，收紧 %d 步，"
                "峰值闭合负载 %d，电流峰值原值 %d，最高限矩 %d，最高温度 %d°C，"
                "末次实测 %d 格，目标 %d 格",
                g.end - g.start,
                g.min_angle,
                g.max_age_ms,
                g.samples,
                g.contact,
                g.moving,
                g.steps,
                g.peak_load,
                g.peak_current,
                g.peak_limit,
                g.peak_temperature,
                g.position,
                g.goal,
            )
