import math

import pytest

from diffdrive import (
    forward,
    integrate_pose,
    inverse,
    odometry_from_ticks,
    saturate_wheel_speeds,
    update_odometry,
)


def test_forward_gerak_lurus():
    v, w = forward(1.0, 1.0, 0.5)
    assert v == pytest.approx(1.0)
    assert w == pytest.approx(0.0)


def test_forward_berputar_di_tempat():
    v, w = forward(-0.25, 0.25, 0.5)
    assert v == pytest.approx(0.0)
    assert w == pytest.approx(1.0)


def test_integrasi_seperempat_lingkaran():
    x = y = theta = 0.0

    for _ in range(1000):
        x, y, theta = integrate_pose(
            x, y, theta, 0.0, math.pi / 2, 0.001
        )

    assert theta == pytest.approx(math.pi / 2, abs=1e-6)


def test_wheel_base_tidak_valid():
    with pytest.raises(ValueError):
        forward(0.5, 0.5, 0.0)


def test_dt_tidak_valid():
    with pytest.raises(ValueError):
        integrate_pose(0, 0, 0, 1, 0, -0.1)


# Inverse Kinematics Tests


def test_inverse_gerak_lurus():
    left, right = inverse(
        v=0.5,
        w=0.0,
        wheel_radius=0.05,
        wheel_base=0.30,
    )

    assert left == pytest.approx(10.0)
    assert right == pytest.approx(10.0)


def test_inverse_berputar_di_tempat():
    left, right = inverse(
        v=0.0,
        w=1.0,
        wheel_radius=0.05,
        wheel_base=0.30,
    )

    assert left == pytest.approx(-3.0)
    assert right == pytest.approx(3.0)


def test_inverse_gerak_melengkung():
    left, right = inverse(
        v=0.5,
        w=1.0,
        wheel_radius=0.05,
        wheel_base=0.30,
    )

    assert left == pytest.approx(7.0)
    assert right == pytest.approx(13.0)


def test_inverse_radius_roda_tidak_valid():
    with pytest.raises(ValueError):
        inverse(0.5, 0.0, 0.0, 0.30)


def test_inverse_wheel_base_tidak_valid():
    with pytest.raises(ValueError):
        inverse(0.5, 0.0, 0.05, 0.0)


def test_saturasi_kecepatan_roda():
    left, right = saturate_wheel_speeds(15.0, 20.0, 10.0)

    assert left == pytest.approx(7.5)
    assert right == pytest.approx(10.0)


def test_saturasi_kecepatan_negatif():
    left, right = saturate_wheel_speeds(-15.0, -20.0, 10.0)

    assert left == pytest.approx(-7.5)
    assert right == pytest.approx(-10.0)


def test_saturasi_kecepatan_tidak_diperlukan():
    left, right = saturate_wheel_speeds(5.0, 8.0, 10.0)

    assert left == pytest.approx(5.0)
    assert right == pytest.approx(8.0)


def test_saturasi_mempertahankan_perbandingan_roda():
    left, right = saturate_wheel_speeds(10.0, 20.0, 5.0)

    assert left == pytest.approx(2.5)
    assert right == pytest.approx(5.0)


def test_saturasi_batas_maksimum_tidak_valid():
    with pytest.raises(ValueError):
        saturate_wheel_speeds(5.0, 10.0, 0.0)


# Encoder-Based Odometry Tests


def test_odometry_gerak_lurus():
    x, y, theta = update_odometry(
        0.0, 0.0, 0.0,
        10.0, 10.0,
        0.05, 0.30,
    )

    assert x == pytest.approx(0.5)
    assert y == pytest.approx(0.0)
    assert theta == pytest.approx(0.0)


def test_odometry_berputar_di_tempat():
    x, y, theta = update_odometry(
        0.0, 0.0, 0.0,
        -3.0, 3.0,
        0.05, 0.30,
    )

    assert x == pytest.approx(0.0)
    assert y == pytest.approx(0.0)
    assert theta == pytest.approx(1.0)


def test_odometry_gerak_melengkung():
    x, y, theta = update_odometry(
        0.0, 0.0, 0.0,
        7.0, 13.0,
        0.05, 0.30,
    )

    assert x == pytest.approx(0.5 * math.sin(1.0))
    assert y == pytest.approx(0.5 * (1.0 - math.cos(1.0)))
    assert theta == pytest.approx(1.0)


def test_odometry_radius_tidak_valid():
    with pytest.raises(ValueError):
        update_odometry(
            0.0, 0.0, 0.0,
            1.0, 1.0,
            0.0, 0.30,
        )


def test_odometry_wheel_base_tidak_valid():
    with pytest.raises(ValueError):
        update_odometry(
            0.0, 0.0, 0.0,
            1.0, 1.0,
            0.05, 0.0,
        )


class TestOdometryFromTicks:
    def test_straight_motion(self):
        x, y, theta = odometry_from_ticks(
            0.0, 0.0, 0.0,
            250, 250,
            500,
            0.05, 0.3,
        )

        assert x == pytest.approx(0.05 * math.pi)
        assert y == pytest.approx(0.0)
        assert theta == pytest.approx(0.0)

    def test_curved_motion(self):
        x, y, theta = odometry_from_ticks(
            0.0, 0.0, 0.0,
            25, 75,
            100,
            0.05, 0.3,
        )

        assert x == pytest.approx(0.15)
        assert y == pytest.approx(0.0401923789)
        assert theta == pytest.approx(math.pi / 6)

    def test_rotation_in_place(self):
        x, y, theta = odometry_from_ticks(
            0.0, 0.0, 0.0,
            -250, 250,
            500,
            0.05, 0.3,
        )

        assert x == pytest.approx(0.0)
        assert y == pytest.approx(0.0)
        assert theta == pytest.approx(math.pi / 3)

    def test_invalid_ticks_per_revolution(self):
        with pytest.raises(ValueError):
            odometry_from_ticks(
                0.0, 0.0, 0.0,
                100, 100,
                0,
                0.05, 0.3,
            )

    def test_invalid_wheel_radius(self):
        with pytest.raises(ValueError):
            odometry_from_ticks(
                0.0, 0.0, 0.0,
                100, 100,
                500,
                0.0, 0.3,
            )
