"""6-DOF Rocket Powered Descent Trajectory Optimization via Convex Optimization.

Implements a two-stage aerospace convex guidance pipeline:
  1. Stage 1 (LCvx): 3-DOF Lossless Convexification (Acikmese & Ploen, 2007) SOCP
     with free final-time golden-section search to find the fuel-optimal flight time
     and warm-start trajectory.
  2. Stage 2 (SCvx): Full 6-DOF Free-Body Successive Convexification (Szmuk & Acikmese, 2018)
     using quaternion attitude kinematics, exact convex tilt cone, +/-15 deg TVC gimbal SOC,
     First-Order Hold (FOH) discretization, virtual control penalty, and adaptive trust region.

World frame (ENU / Z-up, consistent with MuJoCo MJCF):
  +X : Offshore (Tower mast at x = -16 m, Chopsticks extend toward +X, Catch at x = 0)
  +Y : Lateral across Chopsticks gap (Left arm +Y, Right arm -Y; Catch Pins on +/-Y_B)
  +Z : Altitude (Landing Rails at z = 110.0 m; CoM at catch z = 110.0 - 37.5 = 72.5 m)
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
import json
import math
from pathlib import Path
import time
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

SOLVER_INSTALL_HINT = "uv sync --extra fullscale"


def _require_cvxpy():
    try:
        import cvxpy as cp
    except ModuleNotFoundError as exc:
        raise ModuleNotFoundError(
            f"Full-scale 6-DOF convex guidance requires optional extra 'fullscale' "
            f"(cvxpy, clarabel). Install with: `{SOLVER_INSTALL_HINT}`",
            name=exc.name or "cvxpy",
        ) from exc
    return cp


@dataclass(frozen=True)
class Rocket6DOFParams:
    """Physical and constraint parameters for 6-DOF Super Heavy Block 3 terminal catch."""

    g0: float = 9.80665
    # Geometry & Inertia
    height: float = 72.3
    radius: float = 4.5
    com_from_base: float = 26.0
    pin_from_base: float = 63.5          # Catch pins 37.5 m above CoM
    pin_protrusion: float = 0.95         # Outer pin tip at R + 0.95 = 5.45 m
    dry_mass: float = 275_000.0          # [kg]
    init_mass: float = 315_000.0         # [kg] (40 t terminal propellant)
    Ixx: float = 1.12e8                  # Roll/pitch transverse inertia [kg*m^2]
    Iyy: float = 1.12e8                  # Pitch transverse inertia [kg*m^2]
    Izz: float = 5.60e6                  # Axial roll inertia [kg*m^2]

    # Raptor 3 Propulsion & TVC
    T_min: float = 2.15e6                # 2x Raptor 3 @ 40% throttle [N]
    T_max: float = 8.07e6                # 3x Raptor 3 @ 100% throttle [N]
    isp: float = 330.0                   # Sea-level Isp [s]
    max_gimbal_deg: float = 15.0         # +/-15 deg electric TVC cone
    max_rcs_roll_torque: float = 2.5e6   # Differential TVC / hot-gas roll torque [N*m]

    # Attitude, Rate & Tower Safety Constraints
    max_tilt_deg: float = 28.0           # Max tilt cone from vertical [deg]
    max_omega_deg_s: float = 22.0        # Max body angular rate [deg/s]
    tower_keepout_x: float = -4.5        # Minimum CoM x to clear 146 m tower mast at x = -16 m
    rail_z: float = 110.0                # Uncompressed Chopsticks landing rail height [m]
    catch_pin_target_z: float = 110.8    # Terminal SCvx target pin z (0.8 m above rail for clean entry)
    catch_vz_target: float = -1.45       # Gentle terminal downward sink rate [m/s]

    @property
    def pin_above_com(self) -> float:
        return self.pin_from_base - self.com_from_base

    @property
    def alpha_m(self) -> float:
        return 1.0 / (self.isp * self.g0)

    @property
    def inertia_diag(self) -> np.ndarray:
        return np.array([self.Ixx, self.Iyy, self.Izz], dtype=float)

    @property
    def target_com_pos(self) -> np.ndarray:
        return np.array([0.0, 0.0, self.catch_pin_target_z - self.pin_above_com], dtype=float)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class BoundaryConditions6DOF:
    """Initial and terminal 6-DOF boundary states for terminal tower catch."""

    r0: np.ndarray = field(default_factory=lambda: np.array([65.0, 22.0, 410.0], dtype=float))
    v0: np.ndarray = field(default_factory=lambda: np.array([-10.0, -3.5, -42.0], dtype=float))
    # Initial attitude: pitched ~12 deg toward tower, rolled ~6 deg, yawed ~8 deg (misaligned catch pins!)
    euler0_deg: Tuple[float, float, float] = (6.0, -12.0, 8.0)  # (roll, pitch, yaw) XYZ [deg]
    omega0_deg_s: Tuple[float, float, float] = (-1.5, 2.5, -2.0)

    def to_dict(self) -> dict[str, Any]:
        return {
            "r0": np.asarray(self.r0, dtype=float).tolist(),
            "v0": np.asarray(self.v0, dtype=float).tolist(),
            "euler0_deg": [float(v) for v in self.euler0_deg],
            "omega0_deg_s": [float(v) for v in self.omega0_deg_s],
        }


# --- Quaternion & Rotation Utilities (Hamilton [qw, qx, qy, qz], body -> world) ---


def euler_xyz_to_quat(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Convert intrinsic/extrinsic XYZ roll-pitch-yaw [rad] to unit quaternion [qw, qx, qy, qz]."""
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp_, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    qw = cr * cp_ * cy + sr * sp * sy
    qx = sr * cp_ * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp_ * sy
    qz = cr * cp_ * sy - sr * sp * cy
    q = np.array([qw, qx, qy, qz], dtype=float)
    return q / np.linalg.norm(q)


def quat_to_rotmat(q: np.ndarray) -> np.ndarray:
    """Convert quaternion [qw, qx, qy, qz] to 3x3 rotation matrix R_IB (body -> world)."""
    q = q / max(np.linalg.norm(q), 1e-12)
    w, x, y, z = q
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
            [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
            [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=float,
    )


def quat_to_euler_xyz_deg(q: np.ndarray) -> np.ndarray:
    """Convert unit quaternion [qw, qx, qy, qz] to (roll, pitch, yaw) in degrees."""
    R = quat_to_rotmat(q)
    pitch = math.asin(float(np.clip(-R[2, 0], -1.0, 1.0)))
    roll = math.atan2(R[2, 1], R[2, 2])
    yaw = math.atan2(R[1, 0], R[0, 0])
    return np.degrees(np.array([roll, pitch, yaw], dtype=float))


def quat_mul(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return np.array(
        [
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ],
        dtype=float,
    )


def quat_conj(q: np.ndarray) -> np.ndarray:
    return np.array([q[0], -q[1], -q[2], -q[3]], dtype=float)


def thrust_vec_to_quat(t_world: np.ndarray, yaw_rad: float = 0.0) -> np.ndarray:
    """Build quaternion aligning body +Z with world thrust direction and specified yaw."""
    z_b = t_world / max(np.linalg.norm(t_world), 1e-9)
    x_ref = np.array([math.cos(yaw_rad), math.sin(yaw_rad), 0.0])
    y_b = np.cross(z_b, x_ref)
    if np.linalg.norm(y_b) < 1e-6:
        y_b = np.array([0.0, 1.0, 0.0])
    y_b /= np.linalg.norm(y_b)
    x_b = np.cross(y_b, z_b)
    R = np.column_stack([x_b, y_b, z_b])
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        q = np.array(
            [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
        )
    else:
        idx = int(np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
        if idx == 0:
            s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
            q = np.array(
                [(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s]
            )
        elif idx == 1:
            s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
            q = np.array(
                [(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s]
            )
        else:
            s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
            q = np.array(
                [(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s]
            )
    if q[0] < 0.0:
        q = -q
    return q / np.linalg.norm(q)


# --- Stage 1: 3-DOF Lossless Convexification (LCvx) SOCP (warm-start for 6-DOF SCvx) ---


def solve_lcvx_fixed_tf(
    p: Rocket6DOFParams,
    bc: BoundaryConditions6DOF,
    tf: float,
    N: int = 36,
) -> Optional[Dict]:
    """Solve 3-DOF Lossless Convexification SOCP for fixed flight time tf."""
    cp = _require_cvxpy()
    dt = tf / (N - 1)
    g_vec = np.array([0.0, 0.0, -p.g0])

    L_ref = 100.0
    t_ref = math.sqrt(L_ref / p.g0)
    v_ref = L_ref / t_ref
    a_ref = p.g0

    dt_s = dt / t_ref
    g_s = g_vec / a_ref
    r0_s = bc.r0 / L_ref
    v0_s = bc.v0 / v_ref
    rf_s = p.target_com_pos / L_ref
    vf_s = np.array([0.0, 0.0, p.catch_vz_target]) / v_ref

    r = cp.Variable((3, N))
    v = cp.Variable((3, N))
    z = cp.Variable(N)           # ln(m)
    u = cp.Variable((3, N))      # (T/m) / a_ref
    sig = cp.Variable(N)         # (Gamma/m) / a_ref

    z0_init = math.log(p.init_mass)
    z_dry = math.log(p.dry_mass)
    cos_tilt = math.cos(math.radians(min(p.max_tilt_deg, 24.0)))
    alpha_s = p.alpha_m * a_ref * t_ref  # dz/dt_s = -alpha_s * sig

    constraints = [
        r[:, 0] == r0_s,
        v[:, 0] == v0_s,
        z[0] == z0_init,
        r[:, -1] == rf_s,
        v[:, -1] == vf_s,
        z >= z_dry,
        u[0, -1] == 0.0,
        u[1, -1] == 0.0,
    ]

    for k in range(N - 1):
        u_avg = 0.5 * (u[:, k] + u[:, k + 1])
        sig_avg = 0.5 * (sig[k] + sig[k + 1])
        constraints += [
            v[:, k + 1] == v[:, k] + (u_avg + g_s) * dt_s,
            r[:, k + 1] == r[:, k] + 0.5 * (v[:, k] + v[:, k + 1]) * dt_s,
            z[k + 1] == z[k] - alpha_s * sig_avg * dt_s,
        ]

    for k in range(N):
        tk = k * dt
        m_min_k = max(p.dry_mass, p.init_mass - p.alpha_m * p.T_max * tk)
        z0_k = math.log(m_min_k)
        mu_min = (p.T_min / a_ref) * math.exp(-z0_k)
        mu_max = (p.T_max / a_ref) * math.exp(-z0_k)

        constraints += [
            cp.norm(u[:, k], 2) <= sig[k],
            u[2, k] >= sig[k] * cos_tilt,
            sig[k] >= mu_min * (1.0 - (z[k] - z0_k) + 0.5 * cp.square(z[k] - z0_k)),
            sig[k] <= mu_max * (1.0 - (z[k] - z0_k)),
            r[0, k] >= p.tower_keepout_x / L_ref,
            r[2, k] >= rf_s[2] - 0.01,
        ]

    du = u[:, 1:] - u[:, :-1]
    obj = cp.Minimize(-z[-1] + 5e-4 * cp.sum_squares(du))
    prob = cp.Problem(obj, constraints)

    try:
        prob.solve(solver=cp.CLARABEL, tol_gap_abs=1e-7, tol_gap_rel=1e-7, tol_feas=1e-7)
    except Exception:
        prob.solve(solver=cp.SCS)

    if prob.status not in (cp.OPTIMAL, cp.OPTIMAL_INACCURATE) or r.value is None:
        return None

    m_val = np.exp(z.value)
    r_val = r.value * L_ref
    v_val = v.value * v_ref
    T_I = (u.value * a_ref) * m_val[None, :]
    t_grid = np.linspace(0.0, tf, N)

    return {
        "tf": tf,
        "t": t_grid,
        "m": m_val,
        "r": r_val.T,          # (N, 3)
        "v": v_val.T,          # (N, 3)
        "T_I": T_I.T,          # (N, 3)
        "fuel_used_kg": float(p.init_mass - m_val[-1]),
        "status": prob.status,
    }


def solve_lcvx_free_tf(
    p: Rocket6DOFParams,
    bc: BoundaryConditions6DOF,
    N: int = 28,
    tf_range: Tuple[float, float] = (10.0, 24.0),
) -> Dict:
    """Find fuel-optimal flight time tf* for LCvx warm-start via coarse sweep + golden-section search."""
    _require_cvxpy()
    t_start = time.perf_counter()
    coarse_grid = np.linspace(tf_range[0], tf_range[1], 8)
    feasible: List[Tuple[float, Dict]] = []
    for tf in coarse_grid:
        sol = solve_lcvx_fixed_tf(p, bc, float(tf), N=N)
        if sol is not None:
            feasible.append((float(tf), sol))

    if not feasible:
        raise RuntimeError("No feasible LCvx trajectory found in search range!")

    best_idx = int(np.argmin([s["fuel_used_kg"] for _, s in feasible]))
    a = feasible[max(0, best_idx - 1)][0]
    b = feasible[min(len(feasible) - 1, best_idx + 1)][0]
    if b - a < 1.0:
        a = max(tf_range[0], feasible[best_idx][0] - 2.0)
        b = min(tf_range[1], feasible[best_idx][0] + 2.0)

    best_sol = feasible[best_idx][1]
    phi = (math.sqrt(5.0) - 1.0) / 2.0
    c = b - phi * (b - a)
    d = a + phi * (b - a)
    fc = solve_lcvx_fixed_tf(p, bc, c, N=N)
    fd = solve_lcvx_fixed_tf(p, bc, d, N=N)

    for _ in range(6):
        val_c = fc["fuel_used_kg"] if fc is not None else 1e12
        val_d = fd["fuel_used_kg"] if fd is not None else 1e12
        if val_c < best_sol["fuel_used_kg"]:
            best_sol = fc
        if val_d < best_sol["fuel_used_kg"]:
            best_sol = fd
        if val_c < val_d:
            b, d, fd = d, c, fc
            c = b - phi * (b - a)
            fc = solve_lcvx_fixed_tf(p, bc, c, N=N)
        else:
            a, c, fc = c, d, fd
            d = a + phi * (b - a)
            fd = solve_lcvx_fixed_tf(p, bc, d, N=N)

    best_sol["solve_time_s"] = time.perf_counter() - t_start
    return best_sol


# --- Stage 2: Full 6-DOF Free-Body Successive Convexification (SCvx) ---


class Scaled6DOFDynamics:
    """Non-dimensionalized 14-state 6-DOF rocket free-body dynamics for well-conditioned SCvx."""

    def __init__(self, p: Rocket6DOFParams):
        self.p = p
        self.L_ref = 100.0
        self.M_ref = 300_000.0
        self.t_ref = math.sqrt(self.L_ref / p.g0)
        self.v_ref = self.L_ref / self.t_ref
        self.F_ref = self.M_ref * p.g0
        self.tau_ref = self.F_ref * self.L_ref
        self.J_ref = self.M_ref * (self.L_ref ** 2)

        self.J_s = p.inertia_diag / self.J_ref
        self.J_inv_s = 1.0 / self.J_s
        self.l_com_s = p.com_from_base / self.L_ref
        self.alpha_s = p.alpha_m * (self.F_ref * self.t_ref / self.M_ref)
        self.g_s = np.array([0.0, 0.0, -1.0], dtype=float)

    def scale_state(self, m: float, r: np.ndarray, v: np.ndarray, q: np.ndarray, w: np.ndarray) -> np.ndarray:
        return np.concatenate([[m / self.M_ref], r / self.L_ref, v / self.v_ref, q, w * self.t_ref])

    def unscale_state(self, x: np.ndarray) -> Tuple[float, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        m = float(x[0] * self.M_ref)
        r = x[1:4] * self.L_ref
        v = x[4:7] * self.v_ref
        q = x[7:11] / max(np.linalg.norm(x[7:11]), 1e-12)
        w = x[11:14] / self.t_ref
        return m, r, v, q, w

    def scale_ctrl(self, T_B: np.ndarray, tau_z: float) -> np.ndarray:
        return np.concatenate([T_B / self.F_ref, [tau_z / self.tau_ref]])

    def unscale_ctrl(self, u: np.ndarray) -> Tuple[np.ndarray, float]:
        return u[0:3] * self.F_ref, float(u[3] * self.tau_ref)

    def f_batch(self, X: np.ndarray, U: np.ndarray) -> np.ndarray:
        """Vectorized 6-DOF ODE dX/dt_s = f(X, U) for shape X:(14, B), U:(4, B)."""
        m = np.maximum(X[0], 0.1)
        v = X[4:7]
        qw, qx, qy, qz = X[7], X[8], X[9], X[10]
        wx, wy, wz = X[11], X[12], X[13]
        Tx, Ty, Tz, tau_z = U[0], U[1], U[2], U[3]

        T_norm = np.sqrt(Tx * Tx + Ty * Ty + Tz * Tz + 1e-10)
        dm = -self.alpha_s * T_norm

        inv_q2 = 1.0 / np.maximum(qw * qw + qx * qx + qy * qy + qz * qz, 1e-8)
        r00 = 1.0 - 2.0 * (qy * qy + qz * qz) * inv_q2
        r01 = 2.0 * (qx * qy - qw * qz) * inv_q2
        r02 = 2.0 * (qx * qz + qw * qy) * inv_q2
        r10 = 2.0 * (qx * qy + qw * qz) * inv_q2
        r11 = 1.0 - 2.0 * (qx * qx + qz * qz) * inv_q2
        r12 = 2.0 * (qy * qz - qw * qx) * inv_q2
        r20 = 2.0 * (qx * qz - qw * qy) * inv_q2
        r21 = 2.0 * (qy * qz + qw * qx) * inv_q2
        r22 = 1.0 - 2.0 * (qx * qx + qy * qy) * inv_q2

        dvx = (r00 * Tx + r01 * Ty + r02 * Tz) / m
        dvy = (r10 * Tx + r11 * Ty + r12 * Tz) / m
        dvz = (r20 * Tx + r21 * Ty + r22 * Tz) / m - 1.0

        dqw = 0.5 * (-qx * wx - qy * wy - qz * wz)
        dqx = 0.5 * (qw * wx + qy * wz - qz * wy)
        dqy = 0.5 * (qw * wy - qx * wz + qz * wx)
        dqz = 0.5 * (qw * wz + qx * wy - qy * wx)

        Jx, Jy, Jz = self.J_s[0], self.J_s[1], self.J_s[2]
        dwx = (self.l_com_s * Ty - (wy * Jz * wz - wz * Jy * wy)) * self.J_inv_s[0]
        dwy = (-self.l_com_s * Tx - (wz * Jx * wx - wx * Jz * wz)) * self.J_inv_s[1]
        dwz = (tau_z - (wx * Jy * wy - wy * Jx * wx)) * self.J_inv_s[2]

        out = np.empty_like(X)
        out[0] = dm
        out[1:4] = v
        out[4] = dvx
        out[5] = dvy
        out[6] = dvz
        out[7] = dqw
        out[8] = dqx
        out[9] = dqy
        out[10] = dqz
        out[11] = dwx
        out[12] = dwy
        out[13] = dwz
        return out

    def propagate_batch(
        self, X0: np.ndarray, U0: np.ndarray, U1: np.ndarray, dt_s: float, n_sub: int = 4
    ) -> np.ndarray:
        """Vectorized RK4 propagation over one FOH interval for batch size B."""
        h = dt_s / n_sub
        X = X0.copy()
        for j in range(n_sub):
            lam0 = j / n_sub
            lam_m = (j + 0.5) / n_sub
            lam1 = (j + 1.0) / n_sub
            u0 = (1.0 - lam0) * U0 + lam0 * U1
            um = (1.0 - lam_m) * U0 + lam_m * U1
            u1 = (1.0 - lam1) * U0 + lam1 * U1

            k1 = self.f_batch(X, u0)
            k2 = self.f_batch(X + 0.5 * h * k1, um)
            k3 = self.f_batch(X + 0.5 * h * k2, um)
            k4 = self.f_batch(X + h * k3, u1)
            X = X + (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
        return X

    def propagate_interval(
        self, xk: np.ndarray, uk: np.ndarray, uk1: np.ndarray, dt_s: float, n_sub: int = 4
    ) -> np.ndarray:
        return self.propagate_batch(xk[:, None], uk[:, None], uk1[:, None], dt_s, n_sub=n_sub)[:, 0]

    def linearize_all_intervals(
        self, X_bar: np.ndarray, U_bar: np.ndarray, dt_s: float
    ) -> Tuple[List[np.ndarray], List[np.ndarray], List[np.ndarray], List[np.ndarray]]:
        """Batch-linearize all N-1 FOH intervals simultaneously via vectorized central differences."""
        nx, N = X_bar.shape
        nu = U_bar.shape[0]
        M = N - 1
        eps = 1e-5

        n_p = 1 + 2 * nx + 4 * nu
        X_in = np.repeat(X_bar[:, :-1], n_p, axis=1)
        U0_in = np.repeat(U_bar[:, :-1], n_p, axis=1)
        U1_in = np.repeat(U_bar[:, 1:], n_p, axis=1)

        for i in range(nx):
            X_in[i, (1 + 2 * i) :: n_p] += eps
            X_in[i, (1 + 2 * i + 1) :: n_p] -= eps
        off_u0 = 1 + 2 * nx
        for i in range(nu):
            U0_in[i, (off_u0 + 2 * i) :: n_p] += eps
            U0_in[i, (off_u0 + 2 * i + 1) :: n_p] -= eps
        off_u1 = off_u0 + 2 * nu
        for i in range(nu):
            U1_in[i, (off_u1 + 2 * i) :: n_p] += eps
            U1_in[i, (off_u1 + 2 * i + 1) :: n_p] -= eps

        X_out = self.propagate_batch(X_in, U0_in, U1_in, dt_s, n_sub=4)

        A_list, Bm_list, Bp_list, c_list = [], [], [], []
        for k in range(M):
            base = k * n_p
            x_nom = X_out[:, base]
            A = np.zeros((nx, nx))
            for i in range(nx):
                A[:, i] = (X_out[:, base + 1 + 2 * i] - X_out[:, base + 1 + 2 * i + 1]) / (2.0 * eps)
            Bm = np.zeros((nx, nu))
            for i in range(nu):
                Bm[:, i] = (X_out[:, base + off_u0 + 2 * i] - X_out[:, base + off_u0 + 2 * i + 1]) / (
                    2.0 * eps
                )
            Bp = np.zeros((nx, nu))
            for i in range(nu):
                Bp[:, i] = (X_out[:, base + off_u1 + 2 * i] - X_out[:, base + off_u1 + 2 * i + 1]) / (
                    2.0 * eps
                )
            c = x_nom - A @ X_bar[:, k] - Bm @ U_bar[:, k] - Bp @ U_bar[:, k + 1]
            A_list.append(A)
            Bm_list.append(Bm)
            Bp_list.append(Bp)
            c_list.append(c)

        return A_list, Bm_list, Bp_list, c_list


def solve_6dof_scvx(
    p: Rocket6DOFParams,
    bc: BoundaryConditions6DOF,
    N: int = 28,
    max_iters: int = 12,
) -> Dict:
    """Solve full 6-DOF Rocket Catch Powered Descent Guidance via LCvx warm-start + SCvx."""
    cp = _require_cvxpy()
    t_total_start = time.perf_counter()

    lcvx = solve_lcvx_free_tf(p, bc, N=N)
    tf = lcvx["tf"]
    dt = tf / (N - 1)

    dyn = Scaled6DOFDynamics(p)
    dt_s = dt / dyn.t_ref

    q0 = euler_xyz_to_quat(*np.radians(bc.euler0_deg))
    w0 = np.radians(np.array(bc.omega0_deg_s, dtype=float))
    qf = np.array([1.0, 0.0, 0.0, 0.0], dtype=float)
    wf = np.zeros(3, dtype=float)
    rf = p.target_com_pos
    vf = np.array([0.0, 0.0, p.catch_vz_target], dtype=float)

    X_bar = np.zeros((14, N))
    U_bar = np.zeros((4, N))
    yaw0 = math.radians(bc.euler0_deg[2])
    q_list = []
    for k in range(N):
        frac = k / (N - 1)
        yaw_k = (1.0 - frac) * yaw0
        qk = thrust_vec_to_quat(lcvx["T_I"][k], yaw_rad=yaw_k)
        if k == 0:
            qk = q0.copy()
        elif k == N - 1:
            qk = qf.copy()
        if k > 0 and np.dot(qk, q_list[-1]) < 0.0:
            qk = -qk
        q_list.append(qk)

    for k in range(N):
        if k == 0:
            wk = w0.copy()
        elif k == N - 1:
            wk = wf.copy()
        else:
            dq = (q_list[k + 1] - q_list[k - 1]) / (2.0 * dt)
            wk = 2.0 * quat_mul(quat_conj(q_list[k]), dq)[1:4]
        X_bar[:, k] = dyn.scale_state(lcvx["m"][k], lcvx["r"][k], lcvx["v"][k], q_list[k], wk)
        R_k = quat_to_rotmat(q_list[k])
        T_Bk = R_k.T @ lcvx["T_I"][k]
        tan_g = math.tan(math.radians(p.max_gimbal_deg)) * 0.95
        T_Bk[2] = max(T_Bk[2], p.T_min)
        lat = math.hypot(T_Bk[0], T_Bk[1])
        if lat > T_Bk[2] * tan_g:
            scale = (T_Bk[2] * tan_g) / lat
            T_Bk[0] *= scale
            T_Bk[1] *= scale
        U_bar[:, k] = dyn.scale_ctrl(T_Bk, 0.0)

    T_min_s = p.T_min / dyn.F_ref
    T_max_s = p.T_max / dyn.F_ref
    tan_gimbal = math.tan(math.radians(p.max_gimbal_deg))
    tau_z_max_s = p.max_rcs_roll_torque / dyn.tau_ref
    q_xy_max = math.sqrt(0.5 * (1.0 - math.cos(math.radians(p.max_tilt_deg))))
    omega_max_s = math.radians(p.max_omega_deg_s) * dyn.t_ref
    m_dry_s = p.dry_mass / dyn.M_ref

    x0_s = dyn.scale_state(p.init_mass, bc.r0, bc.v0, q0, w0)
    rf_s = rf / dyn.L_ref
    vf_s = vf / dyn.v_ref

    w_nu = 3.0e3
    w_tr = 0.20
    tr_radius = 1.5
    iter_log: List[Dict] = []

    for it in range(1, max_iters + 1):
        t_it = time.perf_counter()

        A_list, Bm_list, Bp_list, c_list = dyn.linearize_all_intervals(X_bar, U_bar, dt_s)

        X = cp.Variable((14, N))
        U = cp.Variable((4, N))
        nu = cp.Variable((14, N - 1))

        cons = [
            X[:, 0] == x0_s,
            X[1:4, -1] == rf_s,
            X[4:7, -1] == vf_s,
            X[7:11, -1] == qf,
            X[11:14, -1] == wf,
            U[0, -1] == 0.0,
            U[1, -1] == 0.0,
            U[3, -1] == 0.0,
        ]

        for k in range(N - 1):
            rhs = (
                A_list[k] @ X[:, k]
                + Bm_list[k] @ U[:, k]
                + Bp_list[k] @ U[:, k + 1]
                + c_list[k]
                + nu[:, k]
            )
            cons.append(X[:, k + 1] == rhs)

        for k in range(N):
            cons += [
                X[0, k] >= m_dry_s,
                X[1, k] >= p.tower_keepout_x / dyn.L_ref,
                X[3, k] >= rf_s[2] - 0.005,
                cp.norm(X[8:10, k], 2) <= q_xy_max,
                cp.norm(X[11:14, k], 2) <= omega_max_s,
                cp.norm(U[0:3, k], 2) <= T_max_s,
                cp.norm(U[0:2, k], 2) <= U[2, k] * tan_gimbal,
                U[2, k] >= 0.0,
                (U_bar[0:3, k] / max(np.linalg.norm(U_bar[0:3, k]), 1e-6)) @ U[0:3, k] >= T_min_s,
                cp.abs(U[3, k]) <= tau_z_max_s,
                cp.norm(X[:, k] - X_bar[:, k], "inf") <= tr_radius,
                cp.norm(U[:, k] - U_bar[:, k], "inf") <= tr_radius,
            ]
            if k >= N - 4:
                cons += [
                    cp.norm(X[1:3, k] - rf_s[0:2], 2) <= 0.04,
                    cp.norm(X[8:10, k], 2) <= math.sqrt(0.5 * (1.0 - math.cos(math.radians(6.0)))),
                ]

        dU = U[:, 1:] - U[:, :-1]
        fuel_cost = -X[0, -1]
        vc_cost = w_nu * cp.norm1(nu)
        smooth_cost = (
            2.0e-3 * cp.sum_squares(dU)
            + 1.0e-3 * cp.sum_squares(U[0:2, :])
            + 5.0e-2 * cp.sum_squares(U[3, :])
        )
        tr_cost = w_tr * (cp.sum_squares(X - X_bar) + cp.sum_squares(U - U_bar))

        prob = cp.Problem(cp.Minimize(fuel_cost + vc_cost + smooth_cost + tr_cost), cons)
        prob.solve(solver=cp.CLARABEL, tol_gap_abs=1e-7, tol_gap_rel=1e-7, tol_feas=1e-7)

        if prob.status not in (cp.OPTIMAL, cp.OPTIMAL_INACCURATE) or X.value is None:
            tr_radius *= 0.6
            continue

        X_new = X.value.copy()
        U_new = U.value.copy()
        for k in range(N):
            qn = np.linalg.norm(X_new[7:11, k])
            if qn > 1e-8:
                X_new[7:11, k] /= qn

        step_dx = float(np.max(np.abs(X_new - X_bar)))
        step_du = float(np.max(np.abs(U_new - U_bar)))
        vc_l1 = float(np.sum(np.abs(nu.value)))

        X_prop = dyn.propagate_batch(X_new[:, :-1], U_new[:, :-1], U_new[:, 1:], dt_s, n_sub=4)
        true_defect = float(np.sum(np.abs(X_new[:, 1:] - X_prop)))

        X_bar = X_new
        U_bar = U_new
        tr_radius = max(0.04, min(1.5, tr_radius * (0.72 if step_dx < 0.25 else 0.90)))
        w_tr = max(0.06, w_tr * 0.85)

        fuel_kg = float(p.init_mass - X_bar[0, -1] * dyn.M_ref)
        iter_log.append(
            {
                "iter": it,
                "fuel_kg": fuel_kg,
                "vc_l1": vc_l1,
                "true_defect_l1": true_defect,
                "step_dx": step_dx,
                "step_du": step_du,
                "solve_ms": (time.perf_counter() - t_it) * 1000.0,
            }
        )

        if it >= 4 and true_defect < 2.5e-4 and vc_l1 < 1e-6 and step_dx < 6e-3:
            break

    x_roll = np.zeros((14, N))
    x_roll[:, 0] = x0_s
    for k in range(N - 1):
        x_roll[:, k + 1] = dyn.propagate_interval(x_roll[:, k], U_bar[:, k], U_bar[:, k + 1], dt_s, n_sub=8)
        x_roll[7:11, k + 1] /= np.linalg.norm(x_roll[7:11, k + 1])

    t_grid = np.linspace(0.0, tf, N)
    m_arr = np.zeros(N)
    r_arr = np.zeros((N, 3))
    v_arr = np.zeros((N, 3))
    q_arr = np.zeros((N, 4))
    w_arr = np.zeros((N, 3))
    R_arr = np.zeros((N, 3, 3))
    euler_deg_arr = np.zeros((N, 3))
    T_B_arr = np.zeros((N, 3))
    tau_z_arr = np.zeros(N)
    gimbal_deg_arr = np.zeros(N)
    tilt_deg_arr = np.zeros(N)
    r_pin_arr = np.zeros((N, 3))

    for k in range(N):
        mk, rk, vk, qk, wk = dyn.unscale_state(X_bar[:, k])
        TBk, tzk = dyn.unscale_ctrl(U_bar[:, k])
        Rk = quat_to_rotmat(qk)
        m_arr[k] = mk
        r_arr[k] = rk
        v_arr[k] = vk
        q_arr[k] = qk
        w_arr[k] = wk
        R_arr[k] = Rk
        euler_deg_arr[k] = quat_to_euler_xyz_deg(qk)
        T_B_arr[k] = TBk
        tau_z_arr[k] = tzk
        gimbal_deg_arr[k] = math.degrees(math.atan2(math.hypot(TBk[0], TBk[1]), max(TBk[2], 1e-3)))
        tilt_deg_arr[k] = math.degrees(math.acos(float(np.clip(Rk[2, 2], -1.0, 1.0))))
        r_pin_arr[k] = rk + Rk @ np.array([0.0, 0.0, p.pin_above_com])

    _, r_roll_end, v_roll_end, q_roll_end, _ = dyn.unscale_state(x_roll[:, -1])
    rollout_pos_err_m = float(np.linalg.norm(r_roll_end - rf))
    rollout_vel_err_m_s = float(np.linalg.norm(v_roll_end - vf))
    rollout_att_err_deg = float(np.linalg.norm(quat_to_euler_xyz_deg(q_roll_end)))

    return {
        "tf": float(tf),
        "t": t_grid,
        "m": m_arr,
        "r": r_arr,
        "r_pin": r_pin_arr,
        "v": v_arr,
        "q": q_arr,
        "R": R_arr,
        "euler_deg": euler_deg_arr,
        "omega_deg_s": np.degrees(w_arr),
        "T_B": T_B_arr,
        "T_norm": np.linalg.norm(T_B_arr, axis=1),
        "tau_z": tau_z_arr,
        "gimbal_deg": gimbal_deg_arr,
        "tilt_deg": tilt_deg_arr,
        "fuel_used_kg": float(p.init_mass - m_arr[-1]),
        "lcvx_fuel_kg": float(lcvx["fuel_used_kg"]),
        "lcvx_r": lcvx["r"],
        "iter_log": iter_log,
        "rollout_pos_err_m": rollout_pos_err_m,
        "rollout_vel_err_m_s": rollout_vel_err_m_s,
        "rollout_att_err_deg": rollout_att_err_deg,
        "total_solve_time_s": time.perf_counter() - t_total_start,
    }


def sample_reference(sol: Dict, t: float) -> Dict:
    """Linearly/SLERP-like interpolate the 6-DOF SCvx reference trajectory at arbitrary time t."""
    t_grid = sol["t"]
    if t <= t_grid[0]:
        k0, k1, alpha = 0, 0, 0.0
    elif t >= t_grid[-1]:
        k0, k1, alpha = len(t_grid) - 1, len(t_grid) - 1, 0.0
    else:
        idx = int(np.searchsorted(t_grid, t)) - 1
        idx = max(0, min(len(t_grid) - 2, idx))
        k0, k1 = idx, idx + 1
        alpha = float((t - t_grid[k0]) / max(t_grid[k1] - t_grid[k0], 1e-9))

    def lerp(arr: np.ndarray) -> np.ndarray:
        return (1.0 - alpha) * arr[k0] + alpha * arr[k1]

    q0, q1 = sol["q"][k0], sol["q"][k1]
    if np.dot(q0, q1) < 0.0:
        q1 = -q1
    q_ref = (1.0 - alpha) * q0 + alpha * q1
    q_ref /= max(np.linalg.norm(q_ref), 1e-12)

    return {
        "m": float((1.0 - alpha) * sol["m"][k0] + alpha * sol["m"][k1]),
        "r": lerp(sol["r"]),
        "v": lerp(sol["v"]),
        "q": q_ref,
        "omega": np.radians(lerp(sol["omega_deg_s"])),
        "T_B": lerp(sol["T_B"]),
        "tau_z": float((1.0 - alpha) * sol["tau_z"][k0] + alpha * sol["tau_z"][k1]),
    }


_SCVX_ARRAY_KEYS = (
    "t",
    "m",
    "r",
    "r_pin",
    "v",
    "q",
    "R",
    "euler_deg",
    "omega_deg_s",
    "T_B",
    "T_norm",
    "tau_z",
    "gimbal_deg",
    "tilt_deg",
    "lcvx_r",
)


def save_scvx_solution(sol: Dict, out_dir: Path) -> Tuple[Path, Path]:
    """Persist SCvx solution arrays (pickle-free NPZ) and scalar/iteration metadata (JSON)."""
    out = Path(out_dir).resolve()
    out.mkdir(parents=True, exist_ok=True)
    npz_path = out / "scvx_solution.npz"
    meta_path = out / "scvx_meta.json"

    np.savez_compressed(npz_path, **{k: np.asarray(sol[k], dtype=float) for k in _SCVX_ARRAY_KEYS})
    meta = {
        "tf": float(sol["tf"]),
        "fuel_used_kg": float(sol["fuel_used_kg"]),
        "lcvx_fuel_kg": float(sol["lcvx_fuel_kg"]),
        "rollout_pos_err_m": float(sol["rollout_pos_err_m"]),
        "rollout_vel_err_m_s": float(sol["rollout_vel_err_m_s"]),
        "rollout_att_err_deg": float(sol["rollout_att_err_deg"]),
        "total_solve_time_s": float(sol["total_solve_time_s"]),
        "iter_log": sol["iter_log"],
    }
    meta_path.write_text(json.dumps(meta, indent=2, ensure_ascii=False), encoding="utf-8")
    return npz_path, meta_path


def load_scvx_solution(run_dir: Path) -> Dict:
    """Load persisted SCvx solution (NPZ + JSON) without pickle."""
    base = Path(run_dir).resolve()
    npz_path = base / "scvx_solution.npz"
    meta_path = base / "scvx_meta.json"
    if not npz_path.is_file() or not meta_path.is_file():
        raise FileNotFoundError(
            f"Missing persisted SCvx artifacts in {base} (expected scvx_solution.npz and scvx_meta.json)."
        )
    meta = json.loads(meta_path.read_text(encoding="utf-8"))
    with np.load(npz_path, allow_pickle=False) as arrays:
        data = {k: arrays[k].copy() for k in _SCVX_ARRAY_KEYS}
    data.update(meta)
    return data
