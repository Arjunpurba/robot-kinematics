
"""Kinematika robot differential drive."""

import math


def forward(v_left: float, v_right: float, wheel_base: float) -> tuple[float, float]:
    """Kecepatan roda kiri/kanan menjadi kecepatan linier dan sudut."""
    v = (v_right + v_left) / 2.0
    w = (v_right - v_left) / wheel_base
    return v, w


def integrate_pose(
    x: float, y: float, theta: float, v: float, w: float, dt: float
) -> tuple[float, float, float]:
    """Perbarui pose robot dengan integrasi Euler selama dt detik."""
    x += v * math.cos(theta) * dt
    y += v * math.sin(theta) * dt
    theta = math.atan2(
        math.sin(theta + w * dt),
        math.cos(theta + w * dt),
    )
    return x, y, theta


def inverse(v: float, w: float, wheel_base: float) -> tuple[float, float]:
    """Kecepatan linear dan sudut menjadi kecepatan roda kiri dan kanan."""
    v_left = v - w * wheel_base / 2.0
    v_right = v + w * wheel_base / 2.0
    return v_left, v_right


def saturate(
    v_left: float,
    v_right: float,
    v_max: float,
) -> tuple[float, float]:
    """Batasi kecepatan roda dengan mempertahankan rasio."""
    if v_max <= 0:
        raise ValueError("v_max harus lebih besar dari 0")

    peak = max(abs(v_left), abs(v_right))

    if peak <= v_max:
        return v_left, v_right

    scale = v_max / peak

    return v_left * scale, v_right * scale

def odometry_from_ticks(
    ticks_l: int,
    ticks_r: int,
    ticks_per_rev: int,
    wheel_radius: float,
    wheel_base: float,
) -> tuple[float, float, float]:
    """Hitung perubahan pose robot berdasarkan tick encoder."""

    if ticks_per_rev <= 0:
        raise ValueError("ticks_per_rev harus lebih besar dari 0")

    if wheel_radius <= 0:
        raise ValueError("wheel_radius harus lebih besar dari 0")

    if wheel_base <= 0:
        raise ValueError("wheel_base harus lebih besar dari 0")

    # Konversi tick encoder menjadi jarak roda
    distance_left = (
        2 * math.pi * wheel_radius * ticks_l / ticks_per_rev
    )

    distance_right = (
        2 * math.pi * wheel_radius * ticks_r / ticks_per_rev
    )

    # Hitung perubahan jarak dan sudut robot
    distance_center = (distance_left + distance_right) / 2.0
    delta_theta = (distance_right - distance_left) / wheel_base

    # Hitung perubahan posisi dalam koordinat lokal robot
    if abs(delta_theta) < 1e-9:
        delta_x = distance_center
        delta_y = 0.0
    else:
        radius_turn = distance_center / delta_theta
        delta_x = radius_turn * math.sin(delta_theta)
        delta_y = radius_turn * (1 - math.cos(delta_theta))

    return delta_x, delta_y, delta_theta
