"""SE(3) geometric tracking controller with flatness feedforward and disturbance rejection."""

from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np

from .dynamics import (
    BOOSTER_MASS,
    DRONE_MASS,
    DRONE_Z,
    MAX_ROTOR_N,
    MIXER,
    MIXER_INV,
    ROTOR_DRAG_COEFF,
    booster_dof_adr,
    nominal_composite_inertia,
)

KP_POS = np.array([4.0, 4.0, 14.0])
KV_POS = np.array([3.8, 3.8, 6.0])
KR_ATT = np.array([500.0, 500.0, 12.0])
KW_ATT = np.array([100.0, 100.0, 4.0])
REF_MASS = BOOSTER_MASS + DRONE_MASS
REF_INERTIA = nominal_composite_inertia(BOOSTER_MASS, DRONE_MASS)

GAMMA_F = np.array([28.0, 28.0, 65.0])
GAMMA_M = np.array([35.0, 35.0, 6.0])
ADAPT_CP = 1.2
ADAPT_CR = 1.5
DOB_OMEGA_F = 12.0
DOB_OMEGA_M = 18.0
FORCE_EST_BOUND = 45.0
TORQUE_EST_BOUND = 25.0


@dataclass(frozen=True)
class FlightControllerSpec:
    """Configuration flags for controller ablation, compensation, and mass-mismatch runs."""

    use_attitude_ff: bool = True
    drag_ff_coeff: float = ROTOR_DRAG_COEFF
    assumed_booster_mass: float | None = None
    compensator: str = "none"
    with_booster: bool = True
    assumed_drone_mass: float | None = None


class DisturbanceCompensator:
    """Online 6-DOF wrench compensator supporting Goodarzi adaptive and momentum DOB."""

    def __init__(self, mode: str = "none") -> None:
        if mode not in ("none", "adaptive", "dob"):
            raise ValueError(f"Unsupported compensator mode: {mode!r}")
        self.mode = mode
        self.force_hat = np.zeros(3)
        self.torque_hat = np.zeros(3)
        self._z_force: np.ndarray | None = None
        self._z_torque: np.ndarray | None = None
        self._prev_collective = 0.0
        self._prev_moment = np.zeros(3)

    def pre_step(
        self,
        dt: float,
        ctrl_mass: float,
        ctrl_inertia: np.ndarray,
        rot: np.ndarray,
        vel_est: np.ndarray,
        omega: np.ndarray,
        drag_coeff: float,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Update momentum-observer disturbance estimate (if active) and return (d_f, d_M)."""
        if self.mode == "dob":
            if self._z_force is None or self._z_torque is None:
                self._z_force = ctrl_mass * vel_est.copy()
                self._z_torque = (ctrl_inertia * omega).copy()
            elif dt > 0.0:
                b3 = rot[:, 2]
                drag_vel = vel_est - float(np.dot(b3, vel_est)) * b3
                f_nom = (
                    np.array([0.0, 0.0, -ctrl_mass * 9.81])
                    + self._prev_collective * b3
                    - ctrl_mass * drag_coeff * drag_vel
                )
                tau_nom = self._prev_moment - np.cross(omega, ctrl_inertia * omega)
                self._z_force = self._z_force + dt * (f_nom + self.force_hat)
                self._z_torque = self._z_torque + dt * (tau_nom + self.torque_hat)
                self.force_hat = np.clip(
                    DOB_OMEGA_F * (ctrl_mass * vel_est - self._z_force),
                    -FORCE_EST_BOUND,
                    FORCE_EST_BOUND,
                )
                self.torque_hat = np.clip(
                    DOB_OMEGA_M * (ctrl_inertia * omega - self._z_torque),
                    -TORQUE_EST_BOUND,
                    TORQUE_EST_BOUND,
                )
        return self.force_hat.copy(), self.torque_hat.copy()

    def post_step(
        self,
        dt: float,
        e_pos: np.ndarray,
        e_vel: np.ndarray,
        e_rot: np.ndarray,
        e_omega: np.ndarray,
        thrusts: np.ndarray,
        *,
        gamma_f_scale: float | np.ndarray = 1.0,
        gamma_m_scale: float | np.ndarray = 1.0,
    ) -> None:
        """Record applied rotor wrench and advance Lyapunov adaptive law when active."""
        wrench = MIXER @ thrusts
        self._prev_collective = float(wrench[0])
        self._prev_moment = wrench[1:].copy()
        if self.mode == "adaptive" and dt > 0.0:
            self.force_hat = np.clip(
                self.force_hat + dt * GAMMA_F * gamma_f_scale * (e_vel + ADAPT_CP * e_pos),
                -FORCE_EST_BOUND,
                FORCE_EST_BOUND,
            )
            self.torque_hat = np.clip(
                self.torque_hat + dt * GAMMA_M * gamma_m_scale * (e_omega + ADAPT_CR * e_rot),
                -TORQUE_EST_BOUND,
                TORQUE_EST_BOUND,
            )


def vee(skew: np.ndarray) -> np.ndarray:
    """Map a 3x3 skew-symmetric matrix in so(3) to R^3."""
    return np.array([skew[2, 1], skew[0, 2], skew[1, 0]])


def unit_with_derivs(
    vec: np.ndarray, dvec: np.ndarray, ddvec: np.ndarray
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Normalize a smooth 3-vector together with its first two time derivatives."""
    norm = float(np.linalg.norm(vec))
    u = vec / norm
    dnorm = float(np.dot(u, dvec))
    du = (dvec - dnorm * u) / norm
    ddnorm = float(np.dot(u, ddvec) + norm * np.dot(du, du))
    ddu = (ddvec - 2.0 * dnorm * du - ddnorm * u) / norm
    return u, du, ddu


def flatness_feedforward(
    velocity: np.ndarray,
    acceleration: np.ndarray,
    jerk: np.ndarray,
    snap: np.ndarray,
    drag_coeff: float = ROTOR_DRAG_COEFF,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Compute reference SO(3) attitude, angular rate, and angular acceleration."""
    e1 = np.array([1.0, 0.0, 0.0])
    xi = acceleration + [0.0, 0.0, 9.81] + drag_coeff * velocity
    dxi = jerk + drag_coeff * acceleration
    ddxi = snap + drag_coeff * jerk
    b3, db3, ddb3 = unit_with_derivs(xi, dxi, ddxi)
    b2, db2, ddb2 = unit_with_derivs(
        np.cross(b3, e1),
        np.cross(db3, e1),
        np.cross(ddb3, e1),
    )
    b1 = np.cross(b2, b3)
    db1 = np.cross(db2, b3) + np.cross(b2, db3)
    ddb1 = np.cross(ddb2, b3) + 2.0 * np.cross(db2, db3) + np.cross(b2, ddb3)
    rot_d = np.column_stack((b1, b2, b3))
    drot_d = np.column_stack((db1, db2, db3))
    ddrot_d = np.column_stack((ddb1, ddb2, ddb3))
    omega_d = vee(rot_d.T @ drot_d)
    mat = rot_d.T @ ddrot_d
    domega_d = 0.5 * vee(mat - mat.T)
    return rot_d, omega_d, domega_d


def desired_attitude_and_control(
    data,
    booster: int,
    mass: float,
    inertia: np.ndarray,
    target: np.ndarray,
    velocity: np.ndarray,
    acceleration: np.ndarray,
    jerk: np.ndarray | None = None,
    snap: np.ndarray | None = None,
    drag_coeff: float = ROTOR_DRAG_COEFF,
    *,
    model: mujoco.MjModel | None = None,
    spec: FlightControllerSpec | None = None,
    dt: float = 0.0,
    compensator: DisturbanceCompensator | None = None,
    level_attitude: bool = False,
) -> tuple[np.ndarray, np.ndarray]:
    """Compute rotor commands; optional level attitude lets both catch feet seat after touchdown."""
    ctrl_spec = FlightControllerSpec(drag_ff_coeff=drag_coeff) if spec is None else spec
    has_booster = (
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "booster") >= 0
        if model is not None
        else ctrl_spec.with_booster
    )
    assumed_d = DRONE_MASS if ctrl_spec.assumed_drone_mass is None else ctrl_spec.assumed_drone_mass
    if has_booster:
        if ctrl_spec.assumed_booster_mass is not None or ctrl_spec.assumed_drone_mass is not None:
            assumed_b = (
                BOOSTER_MASS
                if ctrl_spec.assumed_booster_mass is None
                else ctrl_spec.assumed_booster_mass
            )
            ctrl_mass = assumed_b + assumed_d
            ctrl_inertia = nominal_composite_inertia(assumed_b, assumed_d, with_booster=True)
            offset_d = assumed_d
        else:
            ctrl_mass = mass
            ctrl_inertia = inertia
            offset_d = (
                float(model.body_mass[model.body("drone").id]) if model is not None else DRONE_MASS
            )
        offset = np.array([0.0, 0.0, DRONE_Z * offset_d / ctrl_mass])
    else:
        if ctrl_spec.assumed_drone_mass is not None:
            ctrl_mass = assumed_d
            ctrl_inertia = nominal_composite_inertia(drone_mass=assumed_d, with_booster=False)
        else:
            ctrl_mass = mass
            ctrl_inertia = inertia
        offset = np.zeros(3)

    j_scale = ctrl_inertia / REF_INERTIA
    kr_eff = KR_ATT * j_scale
    kw_eff = KW_ATT * j_scale
    m_adapt_scale = float(np.sqrt(ctrl_mass / REF_MASS))

    dof = booster_dof_adr(model, booster) if model is not None else (0 if len(data.qvel) == 6 else 2)
    rot = data.xmat[booster].reshape(3, 3)
    v_lin = data.qvel[dof : dof + 3]
    omega = data.qvel[dof + 3 : dof + 6]
    pos = data.xpos[booster] + rot @ offset - offset
    com_velocity = v_lin + rot @ np.cross(omega, offset)
    eff_drag = ctrl_spec.drag_ff_coeff

    if compensator is not None and compensator.mode != "none":
        comp_f, comp_m = compensator.pre_step(
            dt, ctrl_mass, ctrl_inertia, rot, com_velocity, omega, eff_drag
        )
    else:
        comp_f = np.zeros(3)
        comp_m = np.zeros(3)

    jerk_vec = np.zeros(3) if jerk is None else jerk
    snap_vec = np.zeros(3) if snap is None else snap
    if ctrl_spec.use_attitude_ff and not level_attitude:
        _, omega_d, domega_d = flatness_feedforward(
            velocity, acceleration, jerk_vec, snap_vec, eff_drag
        )
    else:
        omega_d = np.zeros(3)
        domega_d = np.zeros(3)

    e_pos = pos - target
    e_vel = com_velocity - velocity
    acc_cmd = acceleration + [0.0, 0.0, 9.81] - KP_POS * e_pos - KV_POS * e_vel - comp_f / ctrl_mass
    xi_des = acc_cmd + eff_drag * com_velocity
    b3d = np.array([0.0, 0.0, 1.0]) if level_attitude else xi_des / np.linalg.norm(xi_des)
    b2d = np.cross(b3d, [1.0, 0.0, 0.0])
    b2d /= np.linalg.norm(b2d)
    desired_rot = np.column_stack((np.cross(b2d, b3d), b2d, b3d))
    e_rot = 0.5 * vee(desired_rot.T @ rot - rot.T @ desired_rot)
    if ctrl_spec.use_attitude_ff:
        rel_rot = rot.T @ desired_rot
        omega_d_body = rel_rot @ omega_d
        e_omega = omega - omega_d_body
        gyro = np.cross(omega, ctrl_inertia * omega)
        ang_acc_ff = ctrl_inertia * (rel_rot @ domega_d - np.cross(omega, omega_d_body))
        moment = -kr_eff * e_rot - kw_eff * e_omega - comp_m + gyro + ang_acc_ff
    else:
        e_omega = omega
        moment = -kr_eff * e_rot - kw_eff * e_omega - comp_m

    collective = ctrl_mass * float(np.dot(acc_cmd, rot[:, 2]))
    thrusts = np.clip(MIXER_INV @ np.r_[collective, moment], 0.0, MAX_ROTOR_N)
    if compensator is not None and compensator.mode != "none":
        compensator.post_step(
            dt,
            e_pos,
            e_vel,
            e_rot,
            e_omega,
            thrusts,
            gamma_f_scale=m_adapt_scale,
            gamma_m_scale=j_scale,
        )
    return thrusts, desired_rot


def flight_control(
    data,
    booster: int,
    mass: float,
    inertia: np.ndarray,
    target: np.ndarray,
    velocity: np.ndarray,
    acceleration: np.ndarray,
    jerk: np.ndarray | None = None,
    snap: np.ndarray | None = None,
    drag_coeff: float = ROTOR_DRAG_COEFF,
    *,
    model: mujoco.MjModel | None = None,
    spec: FlightControllerSpec | None = None,
    dt: float = 0.0,
    compensator: DisturbanceCompensator | None = None,
    level_attitude: bool = False,
) -> np.ndarray:
    """SE(3) geometric controller returning the 4 clipped rotor thrust commands."""
    thrusts, _ = desired_attitude_and_control(
        data,
        booster,
        mass,
        inertia,
        target,
        velocity,
        acceleration,
        jerk,
        snap,
        drag_coeff,
        model=model,
        spec=spec,
        dt=dt,
        compensator=compensator,
        level_attitude=level_attitude,
    )
    return thrusts
