import math


class ThreeWheelKinematics:
    """Kinematika robot omni 3 roda (holonomic).

    Kerangka robot: sumbu x ke depan, sumbu y ke kiri, omega positif
    berlawanan arah jarum jam (CCW). Roda ke-i dipasang pada sudut
    ``wheel_angles[i]`` (diukur dari sumbu x robot, CCW) pada jarak
    ``robot_radius`` dari pusat. Arah gerak roda positif adalah arah
    tangensial CCW.

    Persamaan invers kinematik (kecepatan roda i):

        v_i = -sin(a_i) * vx + cos(a_i) * vy + L * omega
        w_i = v_i / r
    """

    def __init__(
        self,
        wheel_radius,
        robot_radius,
        wheel_angles_deg=(60.0, 180.0, 300.0),
    ):
        if wheel_radius <= 0:
            raise ValueError("wheel_radius must be greater than zero")
        if robot_radius <= 0:
            raise ValueError("robot_radius must be greater than zero")
        if len(wheel_angles_deg) != 3:
            raise ValueError("wheel_angles_deg must contain 3 angles")

        self.wheel_radius = wheel_radius
        self.robot_radius = robot_radius
        self.wheel_angles = tuple(
            math.radians(a) for a in wheel_angles_deg
        )

        # Matriks invers kinematik (3x3): [v1, v2, v3] = M @ [vx, vy, omega]
        self._matrix = [
            [-math.sin(a), math.cos(a), robot_radius]
            for a in self.wheel_angles
        ]

    def inverse(self, vx, vy, omega):
        """Hitung kecepatan sudut tiap roda (rad/s).

        Args:
            vx: kecepatan maju robot (m/s)
            vy: kecepatan ke kiri robot (m/s)
            omega: kecepatan putar robot (rad/s)

        Returns:
            Tuple (w1, w2, w3) dalam rad/s.
        """
        return tuple(
            (row[0] * vx + row[1] * vy + row[2] * omega)
            / self.wheel_radius
            for row in self._matrix
        )

    def inverse_global(self, vx, vy, omega, heading):
        """Seperti ``inverse`` tetapi vx, vy dalam kerangka dunia.

        Args:
            heading: orientasi robot terhadap dunia (rad)
        """
        cos_h = math.cos(heading)
        sin_h = math.sin(heading)
        local_vx = cos_h * vx + sin_h * vy
        local_vy = -sin_h * vx + cos_h * vy
        return self.inverse(local_vx, local_vy, omega)

    def forward(self, w1, w2, w3):
        """Kebalikan dari ``inverse``: kecepatan roda -> (vx, vy, omega)."""
        v = [w * self.wheel_radius for w in (w1, w2, w3)]
        inv = _invert_3x3(self._matrix)
        return tuple(
            sum(inv[i][j] * v[j] for j in range(3)) for i in range(3)
        )

    @staticmethod
    def normalize_speeds(wheel_speeds, max_speed):
        """Skalakan kecepatan roda agar tidak melebihi ``max_speed``
        tanpa mengubah arah gerak robot."""
        if max_speed <= 0:
            raise ValueError("max_speed must be greater than zero")
        peak = max(abs(w) for w in wheel_speeds)
        if peak <= max_speed:
            return tuple(wheel_speeds)
        scale = max_speed / peak
        return tuple(w * scale for w in wheel_speeds)


def _invert_3x3(m):
    a, b, c = m[0]
    d, e, f = m[1]
    g, h, i = m[2]
    det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
    if abs(det) < 1e-12:
        raise ValueError("wheel configuration is singular")
    return [
        [(e * i - f * h) / det, (c * h - b * i) / det, (b * f - c * e) / det],
        [(f * g - d * i) / det, (a * i - c * g) / det, (c * d - a * f) / det],
        [(d * h - e * g) / det, (b * g - a * h) / det, (a * e - b * d) / det],
    ]
