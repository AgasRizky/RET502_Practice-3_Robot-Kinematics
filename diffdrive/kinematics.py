"""Kinematika robot differential drive."""

import math


def forward(
    v_left: float,
    v_right: float,
    wheel_base: float,
) -> tuple[float, float]:
    """Menghitung kecepatan linear dan sudut robot."""
    if wheel_base <= 0:
        raise ValueError("wheel_base must be greater than zero")

    v = 0.5 * (v_left + v_right)
    w = (v_right - v_left) / wheel_base
    return v, w


def inverse(
    v: float,
    w: float,
    wheel_radius: float,
    wheel_base: float,
) -> tuple[float, float]:
    """Menghitung kecepatan sudut roda kiri dan kanan."""
    if wheel_radius <= 0:
        raise ValueError("wheel_radius must be greater than zero")

    if wheel_base <= 0:
        raise ValueError("wheel_base must be greater than zero")

    v_left = (v - (wheel_base / 2.0) * w) / wheel_radius
    v_right = (v + (wheel_base / 2.0) * w) / wheel_radius

    return v_left, v_right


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

def saturate_wheel_speeds(
    v_left: float,
    v_right: float,
    max_speed: float,
) -> tuple[float, float]:
    """Membatasi kecepatan roda secara proporsional."""

    if max_speed <= 0:
        raise ValueError("max_speed must be greater than zero")

    max_wheel_speed = max(abs(v_left), abs(v_right))

    if max_wheel_speed <= max_speed:
        return v_left, v_right

    scale = max_speed / max_wheel_speed

    return v_left * scale, v_right * scale
