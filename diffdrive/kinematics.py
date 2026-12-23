"""Kinematika robot differential drive."""

import math


def forward(v_left: float, v_right: float, wheel_base: float) -> tuple[float, float]:
    """Menghitung kecepatan linear (v) dan kecepatan sudut (w) dari kecepatan roda."""
    if wheel_base <= 0:
        raise ValueError("wheel_base must be greater than zero")

    v = 0.5 * (v_left + v_right)
    w = (v_right - v_left) / wheel_base
    return v, w


def integrate_pose(
    x: float,
    y: float,
    theta: float,
    v: float,
    w: float,
    dt: float,
) -> tuple[float, float, float]:
    """Mengintegrasikan pose (x, y, theta) selama interval waktu dt."""
    if dt < 0:
        raise ValueError("dt must not be negative")

    x += v * math.cos(theta) * dt
    y += v * math.sin(theta) * dt
    theta = math.atan2(
        math.sin(theta + w * dt),
        math.cos(theta + w * dt),
    )
    return x, y, theta
