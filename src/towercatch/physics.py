"""纯 numpy 的几何与摩擦承载计算（不依赖 MuJoCo）。

符号约定：关节角 q > 0 为张开。世界系绕 +Z 的转角 = axis_z * q，
左臂 axis_z=+1，右臂 axis_z=-1。
"""

from __future__ import annotations

import math

import numpy as np

from .mjcf_info import ArmInfo, MjcfInfo

# ----------------------------------------------------------------------- 摩擦承载


def required_normal_force(weight_N: float, mu: float, fraction: float = 1.0,
                          safety_factor: float = 1.0) -> float:
    """每侧所需法向力：2*mu*N >= fraction * m*g * safety_factor。"""
    if mu <= 0:
        raise ValueError("mu 必须 > 0")
    return fraction * weight_N * safety_factor / (2.0 * mu)


def friction_capacity(normal_force_N: float, mu: float) -> float:
    """两侧对称夹持时可承受的竖向载荷（静态上限）。"""
    return 2.0 * mu * normal_force_N


def max_transfer_fraction(normal_force_N: float, mu: float, weight_N: float,
                          safety_factor: float = 1.0) -> float:
    """给定每侧法向力下，满足安全系数的最大载荷转移比例（可大于 1，表示有富余）。"""
    return friction_capacity(normal_force_N, mu) / (weight_N * safety_factor)


def max_normal_force_from_torque(torque_limit_Nm: float, lever_m: float) -> float:
    return torque_limit_Nm / lever_m


# ----------------------------------------------------------------------- 几何


def _rot(theta: float, v: tuple[float, float]) -> np.ndarray:
    c, s = math.cos(theta), math.sin(theta)
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])


def pad_gap(arm: ArmInfo, q: float, center_xy: tuple[float, float], radius: float
            ) -> tuple[float, float]:
    """pad 内表面到圆柱表面的间隙（>0 为有间隙，<0 为穿透）及接触点沿臂方向的位置。

    把 pad 内表面当作臂坐标系下的线段（沿臂长），圆柱当作圆（横截面）。
    返回 (gap_m, foot_x)：foot_x 为圆心在 pad 面上的垂足到 pad 局部 x=0 点的距离。
    """
    theta = arm.axis_z * q
    root = np.array(arm.root[:2])
    inner_y = arm.pad_pos[1] - arm.side * arm.pad_half[1]
    p0 = root + _rot(theta, (0.0, inner_y))
    u = _rot(theta, (1.0, 0.0))
    n_out = _rot(theta, (0.0, float(arm.side)))  # 指向臂体一侧（远离火箭）
    c = np.array(center_xy)
    d = -float(np.dot(c - p0, n_out))  # 圆心到 pad 面的有符号距离，火箭侧为正
    foot = float(np.dot(c - p0, u))
    x0 = arm.pad_pos[0] - arm.pad_half[0]
    x1 = arm.pad_pos[0] + arm.pad_half[0]
    if x0 <= foot <= x1:
        dist = d
    else:  # 垂足落在 pad 外：取到端点的距离，符号沿用 d
        e = p0 + u * min(max(foot, x0), x1)
        dist = math.copysign(float(np.linalg.norm(c - e)), d)
    return dist - radius, foot


def touch_angle(arm: ArmInfo, center_xy: tuple[float, float], radius: float,
                q_lo: float | None = None, q_hi: float = 0.6) -> float | None:
    """闭合时 pad 与圆柱恰好接触的关节角（二分法）；区间内无解返回 None。"""
    lo = arm.q_range[0] if q_lo is None else q_lo
    g_lo = pad_gap(arm, lo, center_xy, radius)[0]
    g_hi = pad_gap(arm, q_hi, center_xy, radius)[0]
    if not (g_hi > 0.0 >= g_lo):
        return None
    a, b = lo, q_hi
    for _ in range(80):
        mid = 0.5 * (a + b)
        if pad_gap(arm, mid, center_xy, radius)[0] > 0.0:
            b = mid
        else:
            a = mid
    return 0.5 * (a + b)


def contact_lever(arm: ArmInfo, q: float, center_xy: tuple[float, float]) -> float:
    """臂根转轴到接触线的力臂：圆心沿臂方向到转轴的距离。"""
    theta = arm.axis_z * q
    u = _rot(theta, (1.0, 0.0))
    return float(np.dot(np.array(center_xy) - np.array(arm.root[:2]), u))


def rocket_center_xy(info: MjcfInfo) -> tuple[float, float]:
    return (info.rocket_pos[0], info.rocket_pos[1])
