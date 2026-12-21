
"""Kinematika robot differential drive."""

import math


def forward(v_left: float, v_right: float, wheel_base: float) -> tuple[float, float]:
    """Kecepatan roda kiri/kanan (m/s) menjadi kecepatan linier dan sudut."""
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
