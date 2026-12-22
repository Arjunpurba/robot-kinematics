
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
