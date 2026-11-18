"""Smooth trajectory generators for point-to-point approach and 3D figure-8 benchmarks."""

from __future__ import annotations

import numpy as np


def quintic(t: float, duration: float) -> np.ndarray:
    """5th-order rest-to-rest Minimum-Jerk profile [pos, vel, acc]."""
    s = np.clip(t / duration, 0.0, 1.0)
    return np.array(
        [
            s**3 * (10 - 15 * s + 6 * s * s),
            30 * s * s * (1 - s) ** 2 / duration,
            60 * s * (1 - s) * (1 - 2 * s) / duration**2,
        ]
    )


def min_snap(t: float, duration: float) -> np.ndarray:
    """7th-order rest-to-rest Minimum-Snap profile and derivatives up to snap."""
    if t <= 0.0:
        return np.zeros(5)
    if t >= duration:
        return np.array([1.0, 0.0, 0.0, 0.0, 0.0])
    s = t / duration
    return np.array(
        [
            s**4 * (35.0 - 84.0 * s + 70.0 * s**2 - 20.0 * s**3),
            140.0 * s**3 * (1.0 - s) ** 3 / duration,
            420.0 * s**2 * (1.0 - s) ** 2 * (1.0 - 2.0 * s) / duration**2,
            840.0 * s * (1.0 - s) * (1.0 - 5.0 * s + 5.0 * s**2) / duration**3,
            840.0 * (1.0 - 12.0 * s + 30.0 * s**2 - 20.0 * s**3) / duration**4,
        ]
    )


def lemniscate_3d(
    t: float,
    duration: float = 15.0,
    radius_x: float = 1.1,
    radius_y: float = 0.75,
    amp_z: float = 0.22,
    center: tuple[float, float, float] | np.ndarray = (0.0, 0.0, 2.5),
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Smooth rest-to-rest 3D Gerono lemniscate with analytical derivatives up to snap."""
    th, dth, ddth, dddth, d4th = 2.0 * np.pi * min_snap(t, duration)
    s1, c1 = np.sin(th), np.cos(th)
    f1 = np.array([[radius_x], [0.0], [amp_z]]) * np.array([s1, c1, -s1, -c1, s1])
    s2, c2 = np.sin(2.0 * th), np.cos(2.0 * th)
    f2 = np.array([[0.0], [radius_y], [0.0]]) * np.array(
        [s2, 2.0 * c2, -4.0 * s2, -8.0 * c2, 16.0 * s2]
    )
    f = f1 + f2
    pos = np.asarray(center, dtype=float) + f[:, 0]
    vel = f[:, 1] * dth
    acc = f[:, 2] * dth**2 + f[:, 1] * ddth
    jerk = f[:, 3] * dth**3 + 3.0 * f[:, 2] * dth * ddth + f[:, 1] * dddth
    snap = (
        f[:, 4] * dth**4
        + 6.0 * f[:, 3] * dth**2 * ddth
        + 3.0 * f[:, 2] * ddth**2
        + 4.0 * f[:, 2] * dth * dddth
        + f[:, 1] * d4th
    )
    return pos, vel, acc, jerk, snap
