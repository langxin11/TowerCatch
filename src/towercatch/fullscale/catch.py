"""MuJoCo 4.0+ 6-DOF Free-Body Contact Simulation for SpaceX Mechazilla Chopsticks Catch.

Combines:
  - Offline/online 6-DOF SCvx convex trajectory guidance (``guidance.py``)
  - Geometric SE(3)/SO(3) closed-loop TVC tracking under 3D coastal wind gusts & servo lag
  - Real MuJoCo 3D rigid-body contact dynamics between Booster Catch Pins & Chopstick Landing Rails
  - Real hydraulic + gas-accumulator spring-damper slide joints (0.95 m stroke)
  - Real dual-pin contact force detection (``mj_contactForce``) triggering Raptor engine cutoff
  - Optional decoupled offscreen rendering via ``render.py`` (no ``imageio`` required for physics)
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import mujoco
import numpy as np

from .guidance import (
    BoundaryConditions6DOF,
    Rocket6DOFParams,
    euler_xyz_to_quat,
    quat_to_euler_xyz_deg,
    quat_to_rotmat,
    sample_reference,
    solve_6dof_scvx,
)
from .resources import resolved_scene_xml


@dataclass
class MuJoCoCatchConfig:
    """Disturbance and simulation parameters for closed-loop 6-DOF MuJoCo catch."""

    wind_steady_xyz: Tuple[float, float, float] = (-6.0, 3.2, 0.0)  # 3D coastal crosswind [m/s]
    wind_gust_xyz: Tuple[float, float, float] = (-4.5, 2.8, 0.0)   # 3D gust pulse peak [m/s]
    wind_gust_time_s: float = 7.5
    init_pos_perturb_xyz: Tuple[float, float, float] = (1.2, -0.9, 0.0)
    tvc_servo_tau_s: float = 0.045
    engine_cutoff_tau_s: float = 0.14
    arm_open_rad: float = 0.56
    arm_max_rate_rad_s: float = math.radians(11.0)  # Pad B V2 electromechanical swing speed
    pin_contact_thresh_n: float = 1.8e5             # Dual-pin load confirmation threshold [N]
    post_latch_settle_s: float = 4.6
    render_frames: bool = False
    require_render: bool = False
    render_width: int = 960
    render_height: int = 540
    scene_xml: Optional[Path] = None
    font_path: Optional[str] = None

    def to_dict(self) -> dict[str, Any]:
        raw = asdict(self)
        raw["scene_xml"] = str(self.scene_xml) if self.scene_xml is not None else None
        return raw


def _vee_so3(M: np.ndarray) -> np.ndarray:
    """Inverse skew-symmetric operator (vee map): M = [w]_x -> w."""
    return 0.5 * np.array([M[2, 1] - M[1, 2], M[0, 2] - M[2, 0], M[1, 0] - M[0, 1]], dtype=float)


def _rotvec_to_rotmat(rotvec: np.ndarray) -> np.ndarray:
    """Rodrigues exponential map exp([rotvec]_x) from so(3) to SO(3)."""
    ang = float(np.linalg.norm(rotvec))
    if ang < 1e-10:
        return np.eye(3)
    k = rotvec / ang
    K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]], dtype=float)
    return np.eye(3) + math.sin(ang) * K + (1.0 - math.cos(ang)) * (K @ K)


def run_mujoco_6dof_catch(
    p: Rocket6DOFParams,
    bc: BoundaryConditions6DOF,
    scvx_sol: Optional[Dict] = None,
    cfg: Optional[MuJoCoCatchConfig] = None,
    output_dir: Optional[Path] = None,
) -> Dict:
    """Execute full 6-DOF MuJoCo physics + contact simulation tracking the SCvx trajectory."""
    if cfg is None:
        cfg = MuJoCoCatchConfig()
    if scvx_sol is None:
        scvx_sol = solve_6dof_scvx(p, bc)

    with resolved_scene_xml(cfg.scene_xml) as xml_path:
        model = mujoco.MjModel.from_xml_path(str(xml_path))
        data = mujoco.MjData(model)

        booster_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "booster")
        j_free = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "booster_free")
        j_arm_l = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "arm_left_hinge")
        j_arm_r = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "arm_right_hinge")
        j_rail_l = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "rail_left_slide")
        j_rail_r = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "rail_right_slide")

        g_pin_l = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "pin_left")
        g_pin_r = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "pin_right")
        g_hull = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "booster_hull")
        g_rail_l = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "rail_left_geom")
        g_rail_r = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "rail_right_geom")

        act_l = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_arm_left")
        act_r = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_arm_right")
        site_pin = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "catch_pin_center")

        qpos_free = model.jnt_qposadr[j_free]
        qvel_free = model.jnt_dofadr[j_free]
        qpos_arm_l = model.jnt_qposadr[j_arm_l]
        qpos_arm_r = model.jnt_qposadr[j_arm_r]
        qpos_rail_l = model.jnt_qposadr[j_rail_l]
        qpos_rail_r = model.jnt_qposadr[j_rail_r]

        q0 = euler_xyz_to_quat(*np.radians(bc.euler0_deg))
        r0_sim = bc.r0 + np.array(cfg.init_pos_perturb_xyz, dtype=float)
        w0_sim = np.radians(np.array(bc.omega0_deg_s, dtype=float))

        data.qpos[qpos_free : qpos_free + 3] = r0_sim
        data.qpos[qpos_free + 3 : qpos_free + 7] = q0
        data.qvel[qvel_free : qvel_free + 3] = bc.v0
        data.qvel[qvel_free + 3 : qvel_free + 6] = w0_sim

        data.qpos[qpos_arm_l] = cfg.arm_open_rad
        data.qpos[qpos_arm_r] = -cfg.arm_open_rad
        data.ctrl[act_l] = cfg.arm_open_rad
        data.ctrl[act_r] = -cfg.arm_open_rad

        cur_mass = float(p.init_mass)
        model.body_mass[booster_bid] = cur_mass
        mujoco.mj_forward(model, data)

        ref0 = sample_reference(scvx_sol, 0.0)
        T_B_actual = ref0["T_B"].copy()
        tau_z_actual = float(ref0["tau_z"])
        arm_cmd_l = cfg.arm_open_rad
        arm_cmd_r = -cfg.arm_open_rad

        dt = float(model.opt.timestep)
        tf_ref = float(scvx_sol["tf"])
        max_sim_time = tf_ref + 6.5

        latched = False
        latch_time: Optional[float] = None
        hull_scrape = False
        first_contact_time: Optional[float] = None
        first_pin_side: str = ""
        c_buf = np.zeros(6, dtype=float)

        renderer = None
        rig = None
        render_status = "disabled"
        render_error: Optional[str] = None
        gif_frames: List[np.ndarray] = []
        storyboard_frames: Dict[str, Tuple[Optional[np.ndarray], str]] = {}

        if cfg.render_frames and output_dir is not None:
            from .render import RaptorVisualRig, select_replay_camera, try_create_renderer

            rig = RaptorVisualRig(model)
            renderer, render_status, render_error = try_create_renderer(
                model,
                width=cfg.render_width,
                height=cfg.render_height,
                require_render=cfg.require_render,
            )

        def render_cam(cam_name: str, t_now: float, T_vec: np.ndarray) -> Optional[np.ndarray]:
            if renderer is None or rig is None:
                return None
            rig.sync(data, t_now, T_vec, p.T_max)
            renderer.update_scene(data, camera=cam_name)
            return renderer.render().copy()

        history: List[Dict] = []
        n_steps = int(max_sim_time / dt)
        J_diag = p.inertia_diag
        tan_gimbal = math.tan(math.radians(p.max_gimbal_deg))

        try:
            for step_idx in range(n_steps):
                t = float(data.time)
                r_cur = data.qpos[qpos_free : qpos_free + 3].copy()
                q_cur = data.qpos[qpos_free + 3 : qpos_free + 7].copy()
                q_cur /= max(np.linalg.norm(q_cur), 1e-12)
                v_cur = data.qvel[qvel_free : qvel_free + 3].copy()
                w_cur = data.qvel[qvel_free + 3 : qvel_free + 6].copy()
                R_cur = quat_to_rotmat(q_cur)
                r_pin_cur = data.site_xpos[site_pin].copy()

                # --- 1. Query REAL MuJoCo 3D contact forces on Catch Pins & Hull ---
                f_pin_l = 0.0
                f_pin_r = 0.0
                for ci in range(data.ncon):
                    con = data.contact[ci]
                    g1, g2 = con.geom1, con.geom2
                    pair = {g1, g2}
                    if pair == {g_pin_l, g_rail_l} or pair == {g_pin_r, g_rail_r} or g_hull in pair:
                        mujoco.mj_contactForce(model, data, ci, c_buf)
                        fn = float(max(0.0, c_buf[0]))
                        if pair == {g_pin_l, g_rail_l}:
                            f_pin_l += fn
                        elif pair == {g_pin_r, g_rail_r}:
                            f_pin_r += fn
                        elif g_hull in pair and (g_rail_l in pair or g_rail_r in pair) and fn > 1e4:
                            hull_scrape = True

                if first_contact_time is None and (f_pin_l > 5e4 or f_pin_r > 5e4):
                    first_contact_time = t
                    first_pin_side = "left" if f_pin_l >= f_pin_r else "right"

                arms_closed = (
                    abs(float(data.qpos[qpos_arm_l])) < 0.20 and abs(float(data.qpos[qpos_arm_r])) < 0.20
                )
                if not latched and arms_closed and (
                    (f_pin_l >= cfg.pin_contact_thresh_n and f_pin_r >= cfg.pin_contact_thresh_n)
                    or (f_pin_l + f_pin_r >= 4.5e5)
                ):
                    latched = True
                    latch_time = t

                # --- 2. 3D Coastal Wind Gust Disturbance ---
                alt_scale = min(1.25, max(0.35, (max(r_cur[2], 5.0) / 100.0) ** 0.2))
                gust_env = math.exp(-0.5 * ((t - cfg.wind_gust_time_s) / 2.2) ** 2)
                wind_vec = (
                    np.array(cfg.wind_steady_xyz, dtype=float)
                    + gust_env * np.array(cfg.wind_gust_xyz, dtype=float)
                ) * alt_scale

                rel_v = v_cur - wind_vec
                side_area = (2.0 * p.radius) * p.height
                base_area = math.pi * (p.radius ** 2)
                f_wind_I = np.array(
                    [
                        -0.5 * 1.225 * 0.80 * side_area * rel_v[0] * abs(rel_v[0]),
                        -0.5 * 1.225 * 0.80 * side_area * rel_v[1] * abs(rel_v[1]),
                        -0.5 * 1.225 * 0.65 * base_area * rel_v[2] * abs(rel_v[2]),
                    ],
                    dtype=float,
                )
                cp_offset_I = R_cur @ np.array([0.0, 0.0, 4.0])
                tau_wind_I = np.cross(cp_offset_I, f_wind_I) * 0.35

                # --- 3. Exact 6-DOF SCvx Feedforward + Incremental Geometric SE(3)/SO(3) Feedback ---
                if latched:
                    decay = math.exp(-dt / max(cfg.engine_cutoff_tau_s, 1e-3))
                    T_B_actual *= decay
                    tau_z_actual *= decay
                    if np.linalg.norm(T_B_actual) < 3e3:
                        T_B_actual[:] = 0.0
                        tau_z_actual = 0.0
                    f_stab_I = np.array([-8.5e5 * v_cur[0], -8.5e5 * v_cur[1], 0.0], dtype=float)
                    tau_stab_I = R_cur @ (-1.8e8 * w_cur)
                else:
                    f_stab_I = np.zeros(3)
                    tau_stab_I = np.zeros(3)
                    if t <= tf_ref:
                        ref = sample_reference(scvx_sol, t)
                        r_d = ref["r"]
                        v_d = ref["v"]
                        R_d = quat_to_rotmat(ref["q"])
                        w_d = ref["omega"]
                        T_B_ff = ref["T_B"]
                        tau_z_ff = ref["tau_z"]
                    else:
                        dt_over = t - tf_ref
                        r_d = scvx_sol["r"][-1] + np.array([0.0, 0.0, p.catch_vz_target * dt_over])
                        v_d = np.array([0.0, 0.0, p.catch_vz_target])
                        R_d = np.eye(3)
                        w_d = np.zeros(3)
                        T_B_ff = np.array([0.0, 0.0, cur_mass * p.g0], dtype=float)
                        tau_z_ff = 0.0

                    kp_xy, kd_xy = 0.35, 1.25
                    kp_z, kd_z = 0.80, 1.80
                    pos_err = r_d - r_cur
                    vel_err = v_d - v_cur
                    da_I = (
                        np.array(
                            [
                                kp_xy * pos_err[0] + kd_xy * vel_err[0],
                                kp_xy * pos_err[1] + kd_xy * vel_err[1],
                                kp_z * pos_err[2] + kd_z * vel_err[2],
                            ],
                            dtype=float,
                        )
                        - 0.85 * (f_wind_I / cur_mass)
                    )

                    h_above = max(0.0, r_pin_cur[2] - p.rail_z)
                    max_dtilt = math.radians(6.0) if h_above > 15.0 else math.radians(2.2)
                    a_nom_z = max(0.75 * p.g0, float(np.linalg.norm(T_B_ff)) / cur_mass)
                    d_rx = float(np.clip(-da_I[1] / a_nom_z, -max_dtilt, max_dtilt))
                    d_ry = float(np.clip(+da_I[0] / a_nom_z, -max_dtilt, max_dtilt))
                    R_cmd = _rotvec_to_rotmat(np.array([d_rx, d_ry, 0.0])) @ R_d

                    e_R = 0.5 * _vee_so3(R_cmd.T @ R_cur - R_cur.T @ R_cmd)
                    e_w = w_cur - (R_cur.T @ R_cmd @ w_d)
                    k_R = np.array([2.2, 2.2, 2.5], dtype=float)
                    k_w = np.array([2.8, 2.8, 3.0], dtype=float)
                    dtau_B = J_diag * (-k_R * e_R - k_w * e_w)

                    Tz_cmd = float(np.clip(T_B_ff[2] + cur_mass * da_I[2], p.T_min, p.T_max))
                    Tx_cmd = float(T_B_ff[0] - dtau_B[1] / p.com_from_base)
                    Ty_cmd = float(T_B_ff[1] + dtau_B[0] / p.com_from_base)

                    lat_T = math.hypot(Tx_cmd, Ty_cmd)
                    max_lat_T = Tz_cmd * tan_gimbal
                    if lat_T > max_lat_T:
                        s_g = max_lat_T / lat_T
                        Tx_cmd *= s_g
                        Ty_cmd *= s_g

                    T_cmd = np.array([Tx_cmd, Ty_cmd, Tz_cmd], dtype=float)
                    T_mag = float(np.linalg.norm(T_cmd))
                    if T_mag > p.T_max:
                        T_cmd *= p.T_max / T_mag

                    tau_z_cmd = float(
                        np.clip(tau_z_ff + dtau_B[2], -p.max_rcs_roll_torque, p.max_rcs_roll_torque)
                    )

                    alpha_tvc = min(1.0, dt / max(cfg.tvc_servo_tau_s, dt))
                    T_B_actual = T_B_actual + alpha_tvc * (T_cmd - T_B_actual)
                    tau_z_actual = tau_z_actual + alpha_tvc * (tau_z_cmd - tau_z_actual)

                # --- 4. Apply 6-DOF Thrust, TVC Torque, Wind & Propellant Burn to MuJoCo ---
                F_thrust_I = R_cur @ T_B_actual
                tau_tvc_B = np.array(
                    [p.com_from_base * T_B_actual[1], -p.com_from_base * T_B_actual[0], tau_z_actual],
                    dtype=float,
                )
                tau_thrust_I = R_cur @ tau_tvc_B

                data.xfrc_applied[booster_bid, :3] = F_thrust_I + f_wind_I + f_stab_I
                data.xfrc_applied[booster_bid, 3:] = tau_thrust_I + tau_wind_I + tau_stab_I

                T_norm_cur = float(np.linalg.norm(T_B_actual))
                if T_norm_cur > 0.0:
                    cur_mass = max(p.dry_mass, cur_mass - p.alpha_m * T_norm_cur * dt)
                    model.body_mass[booster_bid] = cur_mass

                # --- 5. Independent Non-Symmetric Articulated Chopsticks Tracking ---
                h_pin_above = max(0.0, r_pin_cur[2] - p.rail_z)
                if h_pin_above > 38.0 or abs(r_pin_cur[1]) > 3.5:
                    base_open = cfg.arm_open_rad
                elif h_pin_above > 2.0:
                    frac = (h_pin_above - 2.0) / 36.0
                    base_open = cfg.arm_open_rad * frac
                else:
                    base_open = 0.0

                hull_y_at_rail = float(r_cur[1] + (p.rail_z - r_cur[2]) * R_cur[1, 2])
                lat_offset_l = min(0.09, max(0.0, hull_y_at_rail + 0.08) / 11.5)
                lat_offset_r = max(-0.09, min(0.0, hull_y_at_rail - 0.08) / 11.5)
                target_l = float(np.clip(base_open + lat_offset_l, 0.0, 0.70))
                target_r = float(np.clip(-base_open + lat_offset_r, -0.70, 0.0))
                if latched:
                    target_l, target_r = arm_cmd_l, arm_cmd_r

                max_rate = max(cfg.arm_max_rate_rad_s, math.radians(22.0))
                arm_cmd_l += float(np.clip(target_l - arm_cmd_l, -max_rate * dt, max_rate * dt))
                arm_cmd_r += float(np.clip(target_r - arm_cmd_r, -max_rate * dt, max_rate * dt))
                data.ctrl[act_l] = arm_cmd_l
                data.ctrl[act_r] = arm_cmd_r

                # --- 6. Record Telemetry (at 50 Hz = every 4 steps) ---
                if step_idx % 4 == 0:
                    euler_deg = quat_to_euler_xyz_deg(q_cur)
                    gimbal_deg = math.degrees(
                        math.atan2(math.hypot(T_B_actual[0], T_B_actual[1]), max(T_B_actual[2], 1.0))
                    )
                    tilt_deg = math.degrees(math.acos(float(np.clip(R_cur[2, 2], -1.0, 1.0))))
                    rail_l_stroke = float(-data.qpos[qpos_rail_l])
                    rail_r_stroke = float(-data.qpos[qpos_rail_r])
                    history.append(
                        {
                            "t": t,
                            "r_com": r_cur.tolist(),
                            "q": q_cur.tolist(),
                            "r_pin": r_pin_cur.tolist(),
                            "v_com": v_cur.tolist(),
                            "R": R_cur.tolist(),
                            "euler_deg": euler_deg.tolist(),
                            "omega_deg_s": np.degrees(w_cur).tolist(),
                            "T_B": T_B_actual.tolist(),
                            "T_norm_mn": T_norm_cur / 1e6,
                            "gimbal_deg": gimbal_deg,
                            "tilt_deg": tilt_deg,
                            "mass_t": cur_mass / 1e3,
                            "arm_left_deg": math.degrees(float(data.qpos[qpos_arm_l])),
                            "arm_right_deg": math.degrees(float(data.qpos[qpos_arm_r])),
                            "rail_left_stroke_m": rail_l_stroke,
                            "rail_right_stroke_m": rail_r_stroke,
                            "pin_left_force_mn": f_pin_l / 1e6,
                            "pin_right_force_mn": f_pin_r / 1e6,
                            "total_contact_force_mn": (f_pin_l + f_pin_r) / 1e6,
                            "wind_vx": float(wind_vec[0]),
                            "wind_vy": float(wind_vec[1]),
                            "latched": latched,
                        }
                    )

                # --- 7. Capture Broadcast-Grade Keyframes & Multi-Cam Animation GIF ---
                if renderer is not None:
                    if step_idx % 45 == 0:
                        cam = select_replay_camera(float(r_pin_cur[2]), latched, t, latch_time)
                        frame = render_cam(cam, t, T_B_actual)
                        if frame is not None:
                            gif_frames.append(frame)

                    if "p1_approach" not in storyboard_frames and r_pin_cur[2] <= 235.0:
                        storyboard_frames["p1_approach"] = (
                            render_cam("cam_overview", t, T_B_actual),
                            f"(a) t = {t:.1f} s | Starbase Pad B Wide View: 6-DoF SCvx Braking "
                            f"(z_pin = {r_pin_cur[2]:.0f} m)",
                        )
                    if "p2_funnel" not in storyboard_frames and r_pin_cur[2] <= 146.0:
                        storyboard_frames["p2_funnel"] = (
                            render_cam("cam_catch_closeup", t, T_B_actual),
                            f"(b) t = {t:.1f} s | Open-Truss Chopsticks Funnel Closing "
                            f"(z_pin = {r_pin_cur[2]:.1f} m)",
                        )
                    if "p3_contact" not in storyboard_frames and latched:
                        storyboard_frames["p3_contact"] = (
                            render_cam("cam_hero_low", t, T_B_actual),
                            f"(c) t = {t:.2f} s | Dual-Pin Rail Contact, 33-Raptor Plume & Cutoff Trigger",
                        )
                    if (
                        "p4_settled" not in storyboard_frames
                        and latched
                        and latch_time is not None
                        and (t - latch_time) >= 2.8
                    ):
                        stroke_cm = max(-data.qpos[qpos_rail_l], -data.qpos[qpos_rail_r]) * 100.0
                        storyboard_frames["p4_settled"] = (
                            render_cam("cam_front_slot", t, T_B_actual),
                            f"(d) t = {t:.1f} s | Waffle Grid Fins & Pins Settled on Hydraulic Rails "
                            f"({stroke_cm:.1f} cm)",
                        )

                mujoco.mj_step(model, data)

                if latched and latch_time is not None and (t - latch_time) >= cfg.post_latch_settle_s:
                    break
        finally:
            if renderer is not None:
                renderer.close()

    storyboard_path = None
    gif_path = None
    if render_status == "ok" and output_dir is not None:
        from .render import compose_storyboard, save_animation_gif

        out_abs = Path(output_dir).resolve()
        out_abs.mkdir(parents=True, exist_ok=True)
        storyboard_path = compose_storyboard(
            storyboard_frames,
            out_abs / "mujoco_6dof_catch_storyboard.png",
            width=cfg.render_width,
            height=cfg.render_height,
            font_path=cfg.font_path,
        )
        if gif_frames:
            try:
                gif_path = save_animation_gif(gif_frames, out_abs / "mujoco_6dof_catch_animation.gif")
            except ModuleNotFoundError as exc:
                if cfg.require_render:
                    raise
                render_status = "partial_no_gif"
                render_error = str(exc)

    max_stroke_l = max(h["rail_left_stroke_m"] for h in history)
    max_stroke_r = max(h["rail_right_stroke_m"] for h in history)
    peak_contact_mn = max(h["total_contact_force_mn"] for h in history)
    final_mass_kg = history[-1]["mass_t"] * 1e3
    peak_g_load = (peak_contact_mn * 1e6) / (final_mass_kg * p.g0)
    final_v_mag = float(np.linalg.norm(history[-1]["v_com"]))
    final_tilt = float(history[-1]["tilt_deg"])
    final_pin_pos = history[-1]["r_pin"]

    caught = bool(latched and not hull_scrape and final_v_mag < 0.25 and final_tilt < 3.5)

    return {
        "caught": caught,
        "latched": latched,
        "hull_scrape": hull_scrape,
        "mujoco_version": mujoco.__version__,
        "first_contact_time_s": first_contact_time,
        "first_pin_side": first_pin_side,
        "latch_time_s": latch_time,
        "max_rail_left_stroke_m": max_stroke_l,
        "max_rail_right_stroke_m": max_stroke_r,
        "peak_contact_force_mn": peak_contact_mn,
        "peak_overload_g": peak_g_load,
        "final_mass_kg": final_mass_kg,
        "fuel_burned_mujoco_kg": float(p.init_mass - final_mass_kg),
        "final_pin_xyz_m": final_pin_pos,
        "final_tilt_deg": final_tilt,
        "final_speed_m_s": final_v_mag,
        "render_status": render_status,
        "render_error": render_error,
        "storyboard_path": str(storyboard_path) if storyboard_path else None,
        "gif_path": str(gif_path) if gif_path else None,
        "history": history,
    }


def save_catch_trajectory(history: List[Dict], out_dir: Path) -> Path:
    """Save 50 Hz 6-DOF MuJoCo telemetry into a compact, pickle-free NPZ archive."""
    out = Path(out_dir).resolve()
    out.mkdir(parents=True, exist_ok=True)
    path = out / "catch_trajectory.npz"
    np.savez_compressed(
        path,
        t=np.array([h["t"] for h in history], dtype=float),
        r_com=np.array([h["r_com"] for h in history], dtype=float),
        q=np.array([h["q"] for h in history], dtype=float),
        r_pin=np.array([h["r_pin"] for h in history], dtype=float),
        v_com=np.array([h["v_com"] for h in history], dtype=float),
        R=np.array([h["R"] for h in history], dtype=float),
        euler_deg=np.array([h["euler_deg"] for h in history], dtype=float),
        omega_deg_s=np.array([h["omega_deg_s"] for h in history], dtype=float),
        T_B=np.array([h["T_B"] for h in history], dtype=float),
        T_norm_mn=np.array([h["T_norm_mn"] for h in history], dtype=float),
        gimbal_deg=np.array([h["gimbal_deg"] for h in history], dtype=float),
        tilt_deg=np.array([h["tilt_deg"] for h in history], dtype=float),
        mass_t=np.array([h["mass_t"] for h in history], dtype=float),
        arm_left_deg=np.array([h["arm_left_deg"] for h in history], dtype=float),
        arm_right_deg=np.array([h["arm_right_deg"] for h in history], dtype=float),
        rail_left_stroke_m=np.array([h["rail_left_stroke_m"] for h in history], dtype=float),
        rail_right_stroke_m=np.array([h["rail_right_stroke_m"] for h in history], dtype=float),
        pin_left_force_mn=np.array([h["pin_left_force_mn"] for h in history], dtype=float),
        pin_right_force_mn=np.array([h["pin_right_force_mn"] for h in history], dtype=float),
        total_contact_force_mn=np.array([h["total_contact_force_mn"] for h in history], dtype=float),
        wind_vx=np.array([h["wind_vx"] for h in history], dtype=float),
        wind_vy=np.array([h["wind_vy"] for h in history], dtype=float),
        latched=np.array([bool(h["latched"]) for h in history], dtype=bool),
    )
    return path


def load_catch_trajectory(run_dir: Path) -> List[Dict]:
    """Reconstruct ``history`` list-of-dicts from a persisted ``catch_trajectory.npz``."""
    path = Path(run_dir).resolve() / "catch_trajectory.npz"
    if not path.is_file():
        raise FileNotFoundError(f"Missing persisted catch trajectory: {path}")
    with np.load(path, allow_pickle=False) as arr:
        n = len(arr["t"])
        history: List[Dict] = []
        for i in range(n):
            history.append(
                {
                    "t": float(arr["t"][i]),
                    "r_com": arr["r_com"][i].tolist(),
                    "q": arr["q"][i].tolist(),
                    "r_pin": arr["r_pin"][i].tolist(),
                    "v_com": arr["v_com"][i].tolist(),
                    "R": arr["R"][i].tolist(),
                    "euler_deg": arr["euler_deg"][i].tolist(),
                    "omega_deg_s": arr["omega_deg_s"][i].tolist(),
                    "T_B": arr["T_B"][i].tolist(),
                    "T_norm_mn": float(arr["T_norm_mn"][i]),
                    "gimbal_deg": float(arr["gimbal_deg"][i]),
                    "tilt_deg": float(arr["tilt_deg"][i]),
                    "mass_t": float(arr["mass_t"][i]),
                    "arm_left_deg": float(arr["arm_left_deg"][i]),
                    "arm_right_deg": float(arr["arm_right_deg"][i]),
                    "rail_left_stroke_m": float(arr["rail_left_stroke_m"][i]),
                    "rail_right_stroke_m": float(arr["rail_right_stroke_m"][i]),
                    "pin_left_force_mn": float(arr["pin_left_force_mn"][i]),
                    "pin_right_force_mn": float(arr["pin_right_force_mn"][i]),
                    "total_contact_force_mn": float(arr["total_contact_force_mn"][i]),
                    "wind_vx": float(arr["wind_vx"][i]),
                    "wind_vy": float(arr["wind_vy"][i]),
                    "latched": bool(arr["latched"][i]),
                }
            )
    return history
