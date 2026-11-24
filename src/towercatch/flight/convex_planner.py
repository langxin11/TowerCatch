"""Desktop SOCP approach guidance with an exact first-order-hold snap spline."""

from __future__ import annotations

from dataclasses import dataclass
import math
import time
from typing import Any

import numpy as np

from .dynamics import BOOSTER_MASS, DRONE_MASS, MAX_ROTOR_N, ROTOR_DRAG_COEFF

SOLVER_INSTALL_HINT = "uv sync --extra fullscale"


def _require_cvxpy():
    try:
        import cvxpy as cp
    except ModuleNotFoundError as exc:
        raise ModuleNotFoundError(
            "Desktop convex approach guidance requires optional extra 'fullscale' "
            f"(cvxpy, clarabel). Install with: `{SOLVER_INSTALL_HINT}`",
            name=exc.name or "cvxpy",
        ) from exc
    return cp


def _eval_foh_snap(t, t_knots, pos, vel, acc, jerk, snap):
    """Evaluate the exact quintic position spline, preserving endpoint states."""
    if t <= float(t_knots[0]):
        return tuple(state[0].copy() for state in (pos, vel, acc, jerk, snap))
    if t >= float(t_knots[-1]):
        return tuple(state[-1].copy() for state in (pos, vel, acc, jerk, snap))

    k = int(np.searchsorted(t_knots, t, side="right")) - 1
    tau = t - t_knots[k]
    h = t_knots[k + 1] - t_knots[k]
    ds = (snap[k + 1] - snap[k]) / h
    s = snap[k] + ds * tau
    j = jerk[k] + snap[k] * tau + 0.5 * ds * tau**2
    a = acc[k] + jerk[k] * tau + 0.5 * snap[k] * tau**2 + ds * tau**3 / 6.0
    v = (
        vel[k] + acc[k] * tau + 0.5 * jerk[k] * tau**2
        + snap[k] * tau**3 / 6.0 + ds * tau**4 / 24.0
    )
    r = (
        pos[k] + vel[k] * tau + 0.5 * acc[k] * tau**2
        + jerk[k] * tau**3 / 6.0 + snap[k] * tau**4 / 24.0 + ds * tau**5 / 120.0
    )
    return r, v, a, j, s


@dataclass(frozen=True)
class ConvexApproachParams:
    """Physical limits and objective weights for the booster and drone assembly."""

    duration_s: float = 5.6
    num_knots: int = 61
    mass_kg: float = BOOSTER_MASS + DRONE_MASS
    gravity_mps2: float = 9.81
    drag_coeff_inv_s: float = ROTOR_DRAG_COEFF
    max_rotor_thrust_N: float = MAX_ROTOR_N
    thrust_margin: float = 0.85
    min_thrust_fraction: float = 0.35
    max_tilt_deg: float = 12.0
    keepout_x_m: float = 1.18
    min_altitude_margin_m: float = 0.02
    corridor_radius_min_m: float = 0.06
    corridor_glide_tan: float = 1.2
    snap_weight: float = 1.0
    jerk_weight: float = 0.05


@dataclass
class ConvexApproachTrajectory:
    """Knot states in (num_knots, 3) arrays and densely sampled constraint metrics."""

    t_knots: np.ndarray
    pos: np.ndarray
    vel: np.ndarray
    acc: np.ndarray
    jerk: np.ndarray
    snap: np.ndarray
    params: ConvexApproachParams
    solver_status: str
    solve_time_ms: float
    max_tilt_deg: float
    peak_thrust_N: float
    min_x_m: float
    min_z_m: float

    def eval(self, t: float) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Evaluate position through snap, clamping to the stored endpoint states."""
        return _eval_foh_snap(
            t, self.t_knots, self.pos, self.vel, self.acc, self.jerk, self.snap,
        )

    def summary_dict(self) -> dict[str, Any]:
        """Return solver statistics and metrics sampled ten times per knot interval."""
        return {
            "duration_s": float(self.params.duration_s),
            "num_knots": int(self.params.num_knots),
            "solver_status": str(self.solver_status),
            "solve_time_ms": float(self.solve_time_ms),
            "max_tilt_deg": float(self.max_tilt_deg),
            "max_tilt_limit_deg": float(self.params.max_tilt_deg),
            "peak_thrust_N": float(self.peak_thrust_N),
            "thrust_limit_N": float(self.params.thrust_margin * 4.0 * self.params.max_rotor_thrust_N),
            "min_x_m": float(self.min_x_m),
            "keepout_x_m": float(self.params.keepout_x_m),
            "min_z_m": float(self.min_z_m),
        }


def plan_convex_approach(
    start_pos,
    goal_pos,
    params: ConvexApproachParams | None = None,
    *,
    start_vel=None,
    goal_vel=None,
) -> ConvexApproachTrajectory:
    """Minimize snap and jerk subject to thrust, tilt, keepout, and funnel limits.

    Limits are imposed at the knots; the exact FOH snap integration produces a
    continuous reference through snap on the K - 1 intervening intervals.
    """
    cp = _require_cvxpy()
    params = ConvexApproachParams() if params is None else params
    if params.num_knots < 2 or not math.isfinite(params.duration_s) or params.duration_s <= 0.0:
        raise ValueError("Convex approach requires at least two knots and a positive finite duration.")
    start_pos = np.asarray(start_pos, dtype=float)
    goal_pos = np.asarray(goal_pos, dtype=float)
    start_vel = np.zeros(3) if start_vel is None else np.asarray(start_vel, dtype=float)
    goal_vel = np.zeros(3) if goal_vel is None else np.asarray(goal_vel, dtype=float)
    K = params.num_knots
    h = params.duration_s / (K - 1)
    r = cp.Variable((K, 3))
    v = cp.Variable((K, 3))
    a = cp.Variable((K, 3))
    j = cp.Variable((K, 3))
    s = cp.Variable((K, 3))
    constraints = [
        r[0] == start_pos, v[0] == start_vel, a[0] == 0.0, j[0] == 0.0, s[0] == 0.0,
        r[-1] == goal_pos, v[-1] == goal_vel, a[-1] == 0.0, j[-1] == 0.0, s[-1] == 0.0,
        j[1:] == j[:-1] + 0.5 * h * (s[:-1] + s[1:]),
        a[1:] == a[:-1] + h * j[:-1] + h**2 * (s[:-1] / 3.0 + s[1:] / 6.0),
        v[1:] == v[:-1] + h * a[:-1] + 0.5 * h**2 * j[:-1]
        + h**3 * (s[:-1] / 8.0 + s[1:] / 24.0),
        r[1:] == r[:-1] + h * v[:-1] + 0.5 * h**2 * a[:-1] + h**3 / 6.0 * j[:-1]
        + h**4 * (s[:-1] / 30.0 + s[1:] / 120.0),
    ]
    g_vec = np.array([0.0, 0.0, params.gravity_mps2])
    T_max = params.thrust_margin * 4.0 * params.max_rotor_thrust_N
    tilt_tan = math.tan(math.radians(params.max_tilt_deg))
    endpoint_clearance = min(start_pos[0], goal_pos[0]) - params.keepout_x_m
    interior_keepout_margin = min(0.003, 0.25 * endpoint_clearance) if endpoint_clearance > 0.0 else 0.0
    for k in range(K):
        xi_k = a[k] + g_vec + params.drag_coeff_inv_s * v[k]
        drag_speed = params.drag_coeff_inv_s * cp.norm(v[k], 2)
        keepout_margin = interior_keepout_margin if 0 < k < K - 1 else 0.0
        constraints += [
            # Bound physical thrust m * (||xi|| - d * dot(xi, v) / ||xi||).
            cp.norm(xi_k, 2) + drag_speed <= T_max / params.mass_kg,
            xi_k[2] - drag_speed >= params.min_thrust_fraction * params.gravity_mps2,
            cp.SOC(tilt_tan * xi_k[2], xi_k[:2]),
            r[k, 0] >= params.keepout_x_m + keepout_margin,
            r[k, 2] >= goal_pos[2] - params.min_altitude_margin_m,
            cp.SOC(
                params.corridor_radius_min_m
                + params.corridor_glide_tan * (r[k, 2] - goal_pos[2] + params.min_altitude_margin_m),
                r[k, :2] - goal_pos[:2],
            ),
        ]
    objective = cp.Minimize(
        params.snap_weight * cp.sum_squares(s) * h + params.jerk_weight * cp.sum_squares(j) * h
    )
    prob = cp.Problem(objective, constraints)
    solve_start = time.perf_counter()
    prob.solve(solver=cp.CLARABEL)
    solve_time_ms = (time.perf_counter() - solve_start) * 1000.0
    if prob.status not in (cp.OPTIMAL, cp.OPTIMAL_INACCURATE):
        raise RuntimeError(f"Convex approach planning failed with solver status: {prob.status}")

    pos, vel, acc, jerk, snap = (np.asarray(var.value, dtype=float) for var in (r, v, a, j, s))
    t_knots = np.linspace(0.0, params.duration_s, K)
    diagnostic_times = np.linspace(0.0, params.duration_s, (K - 1) * 10 + 1)
    dense_states = np.asarray([
        _eval_foh_snap(t, t_knots, pos, vel, acc, jerk, snap) for t in diagnostic_times
    ])
    dense_pos, dense_vel, dense_acc = (dense_states[:, order] for order in range(3))
    xi = dense_acc + g_vec + params.drag_coeff_inv_s * dense_vel
    xi_norm = np.linalg.norm(xi, axis=1)
    physical_thrust = params.mass_kg * (
        xi_norm - params.drag_coeff_inv_s * np.sum(xi * dense_vel, axis=1) / xi_norm
    )
    tilt_deg = np.degrees(np.arctan2(np.linalg.norm(xi[:, :2], axis=1), xi[:, 2]))
    return ConvexApproachTrajectory(
        t_knots=t_knots,
        pos=pos,
        vel=vel,
        acc=acc,
        jerk=jerk,
        snap=snap,
        params=params,
        solver_status=prob.status,
        solve_time_ms=solve_time_ms,
        max_tilt_deg=float(np.max(tilt_deg)),
        peak_thrust_N=float(np.max(physical_thrust)),
        min_x_m=float(np.min(dense_pos[:, 0])),
        min_z_m=float(np.min(dense_pos[:, 2])),
    )
