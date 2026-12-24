"""Encoder-based odometry untuk robot differential drive."""

import math


def update_odometry(
    x: float,
    y: float,
    theta: float,
    delta_left: float,
    delta_right: float,
    wheel_radius: float,
    wheel_base: float,
) -> tuple[float, float, float]:
    """Memperbarui pose robot berdasarkan perubahan sudut encoder.

    Args:
        x: Posisi X robot (meter).
        y: Posisi Y robot (meter).
        theta: Orientasi robot (radian).
        delta_left: Perubahan sudut encoder roda kiri (radian).
        delta_right: Perubahan sudut encoder roda kanan (radian).
        wheel_radius: Radius roda (meter).
        wheel_base: Jarak antara roda kiri dan kanan (meter).

    Returns:
        Tuple berisi posisi X, posisi Y, dan orientasi baru.
    """
    if wheel_radius <= 0:
        raise ValueError("wheel_radius must be greater than zero")

    if wheel_base <= 0:
        raise ValueError("wheel_base must be greater than zero")

    distance_left = wheel_radius * delta_left
    distance_right = wheel_radius * delta_right

    distance_center = (distance_left + distance_right) / 2.0
    delta_theta = (distance_right - distance_left) / wheel_base

    if abs(delta_theta) < 1e-9:
        midpoint_theta = theta + delta_theta / 2.0
        x += distance_center * math.cos(midpoint_theta)
        y += distance_center * math.sin(midpoint_theta)
    else:
        radius = distance_center / delta_theta
        x += radius * (math.sin(theta + delta_theta) - math.sin(theta))
        y -= radius * (math.cos(theta + delta_theta) - math.cos(theta))

    theta = math.atan2(
        math.sin(theta + delta_theta),
        math.cos(theta + delta_theta),
    )

    return x, y, theta

def odometry_from_ticks(
    x: float,
    y: float,
    theta: float,
    delta_left_ticks: int,
    delta_right_ticks: int,
    ticks_per_revolution: int,
    wheel_radius: float,
    wheel_base: float,
) -> tuple[float, float, float]:
    """Memperbarui pose robot berdasarkan perubahan tick encoder.

    Args:
        x: Posisi X robot (meter).
        y: Posisi Y robot (meter).
        theta: Orientasi robot (radian).
        delta_left_ticks: Perubahan tick encoder roda kiri.
        delta_right_ticks: Perubahan tick encoder roda kanan.
        ticks_per_revolution: Jumlah tick dalam satu putaran roda.
        wheel_radius: Radius roda (meter).
        wheel_base: Jarak antara roda kiri dan kanan (meter).

    Returns:
        Tuple berisi posisi X, posisi Y, dan orientasi baru.
    """
    if ticks_per_revolution <= 0:
        raise ValueError("ticks_per_revolution must be greater than zero")

    delta_left = (2.0 * math.pi * delta_left_ticks) / ticks_per_revolution
    delta_right = (2.0 * math.pi * delta_right_ticks) / ticks_per_revolution

    return update_odometry(
        x,
        y,
        theta,
        delta_left,
        delta_right,
        wheel_radius,
        wheel_base,
    )
