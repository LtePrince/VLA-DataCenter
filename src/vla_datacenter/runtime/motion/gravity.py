"""2080 右主臂的静态重力矩。长度 m，质量 kg，角度 rad，输出 N·m。"""

import math

# stellar_dual_gripper 右侧运动链的 XYZ、RPY、质量和质心。
_LINKS = (
    ((0, 0, 0.138), (0, 0, 0), 0.76710504, (-0.000768106, -0.000057180, -0.006863728)),
    (
        (0, 0, 0),
        (1.5707963, 3.1415926, 0),
        0.69381908,
        (0.000796867, -0.078903259, 0.001118494),
    ),
    (
        (0, -0.31, 0),
        (-1.5707963, 0, 3.14159269),
        0.67246544,
        (0.000145134, -0.001213788, -0.048611368),
    ),
    (
        (0, 0, 0),
        (-1.5707963, 0, 3.14159269),
        0.48451414,
        (-0.000313346, -0.056751924, 0.000760561),
    ),
    (
        (0, -0.27001, 0),
        (1.5707963, -1.5707963, 0),
        0.58368405,
        (0.002655914, 0.002011958, -0.116208554),
    ),
    (
        (0, 0, 0),
        (1.5707963, -1.5707963, 0),
        0.31404060,
        (0.000095015, 0.001078312, -0.000191110),
    ),
    ((0, -0.0235, 0), (1.5707963, 0, 0), 0.00010, (-0.00014, -0.00010, -0.00275)),
)


def _rot(roll, pitch, yaw):
    import numpy as np

    a, b, c = map(math.cos, (roll, pitch, yaw))
    x, y, z = map(math.sin, (roll, pitch, yaw))
    return np.array(
        [
            [b * c, x * y * c - a * z, a * y * c + x * z],
            [b * z, x * y * z + a * c, a * y * z - x * c],
            [-y, x * b, a * b],
        ]
    )


class Gravity:
    def __init__(self):
        import numpy as np

        self.base = (
            _rot(3.1415927, 0, 3.1415927)
            @ _rot(-1.308997, 0, 1.5707964)
            @ _rot(0, 0, math.pi)
        )
        self.offsets = [_rot(*rpy) for _, rpy, _, _ in _LINKS]
        # 法兰、夹爪、两指的合质心与本机 TCP 附加载荷。双指滑动方向对称。
        fingers = 0.05 * np.array([0, 0, 0.144 - 0.049192987])
        flange = 0.04771096 * np.array([0.000253201, -0.000322696, -0.010082901])
        gripper = 0.45 * np.array([-0.000183807, 0.000080503, 0.038143669])
        payload = 0.30 * np.array([0, 0, 0.0593])
        markers = 1e-4 * np.array([0, 0, 0.006 + 0.144 + 0.138])
        mass = 0.04771096 + 0.45 + 0.05 + 0.30 + 2e-4
        self.tip = (
            np.array([0.031, 0, -0.0235])
            + _rot(-1.5708, 0, -1.5708)
            @ (flange + gripper + fingers + payload + markers)
            / mass
        )
        self.mass = np.array([link[2] for link in _LINKS] + [mass])

    def torque(self, q_rad: tuple[float, ...]) -> tuple[float, ...]:
        import numpy as np

        if len(q_rad) != 7 or not all(map(math.isfinite, q_rad)):
            raise ValueError("右臂关节反馈无效")
        origin, attitude = np.zeros(3), self.base
        centers, pivots, axes = [], [], []
        for i, angle in enumerate(q_rad):
            translation, _, _, center = _LINKS[i]
            origin = origin + attitude @ translation
            attitude = attitude @ self.offsets[i] @ _rot(0, 0, angle)
            pivots.append(origin)
            axes.append(attitude[:, 2])
            centers.append(origin + attitude @ center)
        centers.append(origin + attitude @ self.tip)
        # 各轴下游质量矩与竖直向上的补偿力做叉积，再投影到本轴。
        moments = self.mass[:, None] * np.array(centers)
        offsets = np.cumsum(moments[::-1], axis=0)[::-1][:-1]
        offsets -= np.cumsum(self.mass[::-1])[::-1][:-1, None] * pivots
        torque = np.cross(offsets, [0, 0, 9.81])
        return tuple(map(float, np.sum(torque * axes, axis=1)))
