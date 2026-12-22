
import math

import pytest

from diffdrive.kinematics import (
    forward,
    integrate_pose,
    inverse,
    odometry_from_ticks,
    saturate,
)

L = 0.30  # Jarak antar-roda (meter)


def test_maju_lurus():
    v, w = forward(0.5, 0.5, L)
    assert v == pytest.approx(0.5)
    assert w == pytest.approx(0.0)


def test_putar_di_tempat():
    v, w = forward(-0.15, 0.15, L)
    assert v == pytest.approx(0.0)
    assert w == pytest.approx(1.0)


def test_integrasi_seperempat_lingkaran():
    x = y = th = 0.0

    for _ in range(1000):
        x, y, th = integrate_pose(
            x, y, th, 0.0, math.pi / 2, 0.001
        )

    assert th == pytest.approx(math.pi / 2, abs=1e-6)
def test_inverse_kebalikan_forward():
    vl, vr = inverse(0.4, 0.8, L)
    v, w = forward(vl, vr, L)

    assert (v, w) == (
        pytest.approx(0.4),
        pytest.approx(0.8)
    )

def test_saturate_preserves_ratio():
    v_left, v_right = saturate(0.5, 1.0, 0.8)

    assert abs(v_left - 0.4) < 1e-9
    assert abs(v_right - 0.8) < 1e-9


def test_saturate_unchanged_below_limit():
    v_left, v_right = saturate(0.3, 0.5, 0.8)

    assert v_left == 0.3
    assert v_right == 0.5

def test_odometry_maju_lurus():
    dx, dy, theta = odometry_from_ticks(
        100, 100, 100, 0.05, 0.30
    )

    expected_distance = 2 * math.pi * 0.05

    assert dx == pytest.approx(expected_distance)
    assert dy == pytest.approx(0.0)
    assert theta == pytest.approx(0.0)


def test_odometry_putar_di_tempat():
    dx, dy, theta = odometry_from_ticks(
        -50, 50, 100, 0.05, 0.30
    )

    expected_theta = (
        2 * math.pi * 0.05 / 0.30
    )

    assert dx == pytest.approx(0.0, abs=1e-9)
    assert dy == pytest.approx(0.0, abs=1e-9)
    assert theta == pytest.approx(expected_theta)


def test_odometry_invalid_parameter():
    with pytest.raises(ValueError):
        odometry_from_ticks(100, 100, 0, 0.05, 0.30)
