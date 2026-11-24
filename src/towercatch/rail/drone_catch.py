"""Quadrotor-carried booster delivery onto the CAD catch rails."""

from __future__ import annotations

import json
from pathlib import Path

import mujoco
import numpy as np
import pandas as pd

from ..config import load_config
from ..filters import OneEuroFilter
from ..modules import SceneAssemblyConfig, compose_sim_spec, enrich_scene_xml
from ..flight import (
    BOOSTER_MASS,
    DISK_RADIUS,
    DRONE_MASS,
    DRONE_Z,
    HUBS,
    KP_POS,
    KR_ATT,
    KV_POS,
    KW_ATT,
    MAX_ROTOR_N,
    MIXER,
    MIXER_INV,
    ROTOR_DRAG_COEFF,
    YAW_LEVERS,
    DisturbanceCompensator,
    FlightControllerSpec,
    apply_rotor_drag,
    composite_inertia,
    flatness_feedforward,
    flight_control,
    min_snap,
    quintic,
    unit_with_derivs,
    vee,
)
from ..flight.benchmark import wind_wrench
from . import geometry as cad
from .geometry import MM, SIDES
from .hoist_catch import (
    CLOSED,
    CLOSE_DURATION,
    DT,
    catch_keyframe_qpos,
    compute_seating_metrics,
    contact_loads,
    rail_stroke_metrics,
    resolve_catch_addrs,
    smooth,
)

__all__ = [
    "APPROACH_DURATION",
    "CONTACT_COLS",
    "DESCENT_DURATION",
    "DISK_RADIUS",
    "DRONE_MASS",
    "DRONE_Z",
    "DT",
    "DURATION",
    "HOLD_WINDOW",
    "HOVER_DWELL",
    "HUBS",
    "KP_POS",
    "KR_ATT",
    "KV_POS",
    "KW_ATT",
    "MAX_ROTOR_N",
    "MIXER_INV",
    "POSE_COLS",
    "ROTOR_DRAG_COEFF",
    "SEAT",
    "START",
    "STATION",
    "TRANSFER_DURATION",
    "YAW_LEVERS",
    "apply_rotor_drag",
    "composite_inertia",
    "flatness_feedforward",
    "flight_control",
    "make_drone_model",
    "min_snap",
    "quintic",
    "reference",
    "run",
    "run_drone_catch",
    "unit_with_derivs",
    "vee",
]

SEAT = np.array([cad.BOOSTER_X * MM, 0.0, cad.SEATED_BOOSTER_Z * MM])
START = SEAT + [1.65, 0.22, 2.4]
STATION = SEAT + [0, 0, 0.42]
APPROACH_DURATION = 5.6
HOVER_DWELL = 0.65
DESCENT_DURATION = 8.2
DURATION = 19.0
TRANSFER_DURATION = 1.0
HOLD_WINDOW = 17.5
POSE_COLS = "rocket_x rocket_y rocket_z rocket_qw rocket_qx rocket_qy rocket_qz"
CONTACT_COLS = [
    f"rail_{side}_{quantity}_{axis}_N"
    for quantity in ("force", "friction")
    for side in ("l", "r")
    for axis in "xyz"
]


def make_drone_model(
    dt: float = DT,
    *,
    xml_dir: Path | None = None,
    glb_path: Path | None = None,
    start_pos: np.ndarray | None = None,
    rail_compliance: bool = False,
    booster_mass: float = BOOSTER_MASS,
) -> str:
    """Compose the tower + booster + quadrotor capture scene via modular MjSpec."""
    start_pos = START if start_pos is None else np.asarray(start_pos, dtype=float)
    cfg = SceneAssemblyConfig(
        dt=dt,
        with_tower=True,
        with_quadrotor=True,
        with_booster=True,
        start_pos=tuple(start_pos.tolist()),
        model_name="Quadrotor CAD catch",
        rail_compliance=rail_compliance,
        booster_mass=booster_mass,
    )
    xml_str = compose_sim_spec(cfg).to_xml()
    if xml_dir is None:
        return xml_str
    model = mujoco.MjModel.from_xml_string(xml_str)
    total_supported_mass = booster_mass + DRONE_MASS
    slide_z = (
        -min(cfg.rail_stroke_m, (0.6 + 0.5 * total_supported_mass) * 9.81 / cfg.rail_stiffness_Npm)
        if rail_compliance else 0.0
    )
    seated_pos = SEAT.copy()
    if rail_compliance:
        seated_pos[2] += slide_z - 0.0005
    return enrich_scene_xml(
        xml_str,
        xml_dir=xml_dir,
        glb_path=glb_path,
        keyframes=[
            ("seated", catch_keyframe_qpos(model, CLOSED, seated_pos, slide_z=slide_z)),
            ("hover", catch_keyframe_qpos(model, cad.OPEN_ANGLE_RAD, STATION)),
            ("approach", catch_keyframe_qpos(model, cad.OPEN_ANGLE_RAD, start_pos)),
        ],
    )


def reference(
    t: float,
    descent_at: float | None,
    *,
    start_pos: np.ndarray | None = None,
    preload_m: float = 0.035,
):
    if descent_at is None:
        origin = START if start_pos is None else start_pos
        delta = STATION - origin
        profile = min_snap(t, APPROACH_DURATION)
    else:
        # Keep lateral position fixed while approaching a small contact preload.
        origin, delta = STATION, SEAT - STATION - [0, 0, preload_m]
        profile = min_snap(t - descent_at, DESCENT_DURATION)
    position, velocity, acceleration, jerk, snap = profile[:, None] * delta
    return origin + position, velocity, acceleration, jerk, snap


def run_drone_catch(
    out_dir: Path,
    dt: float = DT,
    *,
    planner: str = "min-snap",
    max_tilt_deg: float = 12.0,
    keepout_x_m: float = 1.18,
    start_offset_m: tuple[float, float, float] | None = None,
    init_vel_mps: tuple[float, float, float] | None = None,
    rail_compliance: bool = False,
    compensator: str = "none",
    disturbed: bool = False,
    motor_tau_s: float = 0.0,
) -> bool:
    if planner not in ("min-snap", "convex"):
        raise ValueError("planner must be 'min-snap' or 'convex'")
    comp = DisturbanceCompensator(compensator)
    if not np.isfinite(motor_tau_s) or motor_tau_s < 0.0:
        raise ValueError("motor_tau_s must be finite and >= 0.0")
    ctrl_spec = FlightControllerSpec(
        assumed_booster_mass=BOOSTER_MASS if disturbed else None, compensator=compensator
    )
    start_pos = START.copy() if start_offset_m is None else SEAT + np.asarray(start_offset_m, dtype=float)
    convex_traj = None
    if planner == "convex":
        from ..flight.convex_planner import ConvexApproachParams, plan_convex_approach

        convex_traj = plan_convex_approach(
            start_pos,
            STATION,
            ConvexApproachParams(
                duration_s=APPROACH_DURATION,
                max_tilt_deg=max_tilt_deg,
                keepout_x_m=keepout_x_m,
            ),
            start_vel=init_vel_mps,
        )
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    xml = out_dir / "catch.xml"
    xml.write_text(
        make_drone_model(
            dt,
            xml_dir=out_dir,
            start_pos=start_pos,
            rail_compliance=rail_compliance,
            booster_mass=1.12 * BOOSTER_MASS if disturbed else BOOSTER_MASS,
        ),
        encoding="utf-8",
    )
    model = mujoco.MjModel.from_xml_path(str(xml))
    data = mujoco.MjData(model)
    addrs = resolve_catch_addrs(model)
    free_dof = addrs["free_dof"]
    rotor_ctrl = addrs["rotor_ctrl"]
    if init_vel_mps is not None:
        data.qvel[free_dof : free_dof + 3] = np.asarray(init_vel_mps, dtype=float)
    booster = model.body("booster").id
    drone = model.body("drone").id
    mass = float(model.body_subtreemass[booster])
    inertia = composite_inertia(model, booster, drone)
    offset = np.array([0.0, 0.0, DRONE_Z * DRONE_MASS / mass])
    weight = mass * 9.81
    feet = [model.geom(f"foot_{s}").id for s, _ in SIDES]
    sites = [model.site(f"rail_frame_{s}").id for s, _ in SIDES]
    tracks = [{model.geom(f"{g}_{s}").id for g in ("seat", "ramp_entry", "ramp_exit")} for s, _ in SIDES]
    ground = model.geom("ground").id
    cfg = load_config().controller.force_filter
    support_filter = OneEuroFilter(cfg)
    close_at = hover_since = descent_at = ready_since = transfer_at = release_thrust = None
    data.qpos[addrs["hinge_qpos"]] = cad.OPEN_ANGLE_RAD
    last_force = np.zeros(len(SIDES))
    rotor_state = None
    rows = []
    com_positions = []
    steps = round(DURATION / dt)
    for step in range(steps + 1):
        t = step * dt
        data.qfrc_applied[:] = 0.0
        mujoco.mj_forward(model, data)
        rot = data.xmat[booster].reshape(3, 3)
        com_pos = data.xpos[booster] + rot @ offset - offset
        com_vel = data.qvel[free_dof : free_dof + 3] + rot @ np.cross(
            data.qvel[free_dof + 3 : free_dof + 6], offset
        )
        # Wind acts during powered flight; remove it for transfer and unpowered hold.
        extra_force, extra_torque = wind_wrench(t) if disturbed and transfer_at is None else (None, None)
        apply_rotor_drag(
            model, data, booster, mass, com_vel, extra_force=extra_force, extra_torque=extra_torque
        )
        if close_at is None and t >= APPROACH_DURATION:
            # Require a measured stable hover above the seats before moving the arms.
            at_station = (
                np.linalg.norm(data.xpos[booster] - STATION) < 0.018
                and np.linalg.norm(data.qvel[free_dof : free_dof + 3]) < 0.025
                and data.xmat[booster, 8] > np.cos(np.deg2rad(1.0))
            )
            if at_station:
                hover_since = t if hover_since is None else hover_since
                if t - hover_since >= HOVER_DWELL:
                    close_at = t
            else:
                hover_since = None
        if (
            close_at is not None
            and descent_at is None
            and np.max(np.abs(data.qpos[addrs["hinge_qpos"]] - CLOSED)) < 0.003
        ):
            descent_at = t
        progress = 0.0 if close_at is None else (t - close_at) / CLOSE_DURATION
        angle = cad.OPEN_ANGLE_RAD + (CLOSED - cad.OPEN_ANGLE_RAD) * smooth(progress)
        data.ctrl[addrs["hinge_ctrl"]] = np.clip(
            1650 * (angle - data.qpos[addrs["hinge_qpos"]]) - 110 * data.qvel[addrs["hinge_dof"]],
            -120,
            120,
        )
        if convex_traj is not None and descent_at is None:
            target, velocity, acceleration, jerk, snap = convex_traj.eval(t)
        else:
            # Offset target preload depth by ~7 mm nominal compliant rail sag to preserve seating force.
            preload_m = 0.042 if rail_compliance else 0.035
            target, velocity, acceleration, jerk, snap = reference(
                t, descent_at, start_pos=start_pos, preload_m=preload_m
            )
        if transfer_at is None:
            # Freeze wrench estimation on contact so rail support is not learned as a disturbance.
            comp_dt = dt if (step > 0 and max(last_force) <= 1.0) else 0.0
            thrust_cmd = flight_control(
                data,
                booster,
                mass,
                inertia,
                target,
                velocity,
                acceleration,
                jerk,
                snap,
                model=model,
                dt=comp_dt if compensator != "none" else 0.0,
                compensator=comp if compensator != "none" else None,
                spec=ctrl_spec,
                level_attitude=compensator != "none" and max(last_force) > 1.0,
            )
        else:
            thrust_cmd = release_thrust * (1 - smooth((t - transfer_at) / TRANSFER_DURATION))
        if motor_tau_s > 0.0:
            if rotor_state is None:
                rotor_state = thrust_cmd.copy()
            else:
                rotor_state += min(1.0, dt / motor_tau_s) * (thrust_cmd - rotor_state)
            rotor_state = np.clip(rotor_state, 0.0, MAX_ROTOR_N)
            # Disarm after the thrust ramp, leaving an exactly unpowered hold.
            if transfer_at is not None and t >= transfer_at + TRANSFER_DURATION:
                rotor_state.fill(0.0)
            data.ctrl[rotor_ctrl] = rotor_state
            if compensator == "dob" and transfer_at is None:
                # The next observer update must use the wrench after motor lag and clipping.
                applied_wrench = MIXER @ data.ctrl[rotor_ctrl]
                comp._prev_collective = float(applied_wrench[0])
                comp._prev_moment = applied_wrench[1:].copy()
        else:
            data.ctrl[rotor_ctrl] = thrust_cmd
        mujoco.mj_forward(model, data)
        force, rail_force, friction, grounded = contact_loads(model, data, feet, tracks, sites, ground)
        # Latch touchdown through brief unloading so rail impulses cannot restart adaptation.
        last_force = np.maximum(last_force, force)
        filtered = support_filter.update(force, dt)
        if transfer_at is None:
            if min(force) > 2.0 and min(filtered) > 2.0:
                ready_since = t if ready_since is None else ready_since
                if t - ready_since >= 0.15:
                    transfer_at = t
                    release_thrust = data.ctrl[rotor_ctrl].copy()
            else:
                ready_since = None
        if transfer_at is not None:
            phase = "transfer" if t < transfer_at + TRANSFER_DURATION else "hold"
        elif max(force) > 0:
            phase = "seating"
        elif t < APPROACH_DURATION:
            phase = "approach"
        elif close_at is None:
            phase = "hover"
        elif descent_at is None:
            phase = "closing"
        else:
            phase = "descent"
        com_positions.append(com_pos.copy())
        rows.append(
            [
                t,
                *data.qpos[addrs["hinge_qpos"]],
                *data.xpos[booster],
                *data.xquat[booster],
                *force,
                0.0,
                phase,
                grounded,
                data.qvel[free_dof + 2],
                *data.ctrl[addrs["hinge_ctrl"]],
                *filtered,
                *rail_force.ravel(),
                *friction.ravel(),
                *data.xpos[drone],
                *target,
                sum(data.actuator_force[rotor_ctrl]),
                *data.actuator_force[rotor_ctrl],
            ]
        )
        if addrs["slide_qpos"] is not None:
            # Physical joint displacement: negative values mean rail compression.
            rows[-1].extend(data.qpos[addrs["slide_qpos"]] * 1000.0)
        if step < steps:
            mujoco.mj_step(model, data)
    columns = (
        "t q_l q_r " + POSE_COLS + " support_l_N support_r_N hoist_T phase ground_contact "
        "rocket_vz tau_l tau_r filtered_support_l_N filtered_support_r_N"
    ).split()
    columns += CONTACT_COLS + "drone_x drone_y drone_z ref_x ref_y ref_z drone_thrust_N".split()
    rotor_cols = [f"rotor_{i}_N" for i in range(1, 5)]
    columns += rotor_cols
    if addrs["slide_qpos"] is not None:
        columns += ["rail_slide_l_mm", "rail_slide_r_mm"]
    df = pd.DataFrame(rows, columns=columns)
    run_settings = dict(
        rail_compliance_enabled=bool(rail_compliance),
        compensator_mode=compensator,
        disturbed=bool(disturbed),
        motor_tau_s=float(motor_tau_s),
    )
    for name, value in run_settings.items():
        df[name] = value
    df.to_csv(out_dir / "trajectory.csv", index=False)
    first = df[(df.support_l_N > 1) & (df.support_r_N > 1)]
    bilateral = float(first.t.iloc[0]) if len(first) else None
    airborne_mask = (df.support_l_N.abs() + df.support_r_N.abs()).cumsum() == 0
    airborne = df[airborne_mask]
    aligned = df[(df.q_l < 0.005) & (df.q_r < 0.005)]
    aligned_at = float(aligned.t.iloc[0]) if len(aligned) else None
    err = airborne[["rocket_" + a for a in "xyz"]].values - airborne[["ref_" + a for a in "xyz"]].values
    xy_error = float(np.linalg.norm(err[:, :2], axis=1).max())
    z_error = float(np.abs(err[:, 2]).max())
    com_err = (
        np.asarray(com_positions)[airborne_mask.to_numpy()]
        - airborne[["ref_" + a for a in "xyz"]].values
    )
    com_xy_error = float(np.linalg.norm(com_err[:, :2], axis=1).max())
    com_z_error = float(np.abs(com_err[:, 2]).max())
    hold = df[df.t >= HOLD_WINDOW]
    loads = hold[["support_l_N", "support_r_N"]]
    zrange = float(hold.rocket_z.max() - hold.rocket_z.min())
    imbalance = float((loads.sum(axis=1) - weight).abs().max())
    center_error = float(np.linalg.norm(hold[["rocket_x", "rocket_y"]].values - SEAT[:2], axis=1).max())
    flight_errors = {}
    for phase, samples in airborne.groupby("phase", sort=False):
        errors = samples[["rocket_" + a for a in "xyz"]].values - samples[["ref_" + a for a in "xyz"]].values
        flight_errors[phase] = {
            "max_xy_error_m": float(np.linalg.norm(errors[:, :2], axis=1).max()),
            "max_z_error_m": float(np.abs(errors[:, 2]).max()),
        }
    descent = df[df.phase == "descent"]
    descent_speed = float(-descent.rocket_vz.min()) if len(descent) else None
    touch = df[(df.support_l_N > 0) | (df.support_r_N > 0)]
    touchdown_speed = abs(float(touch.rocket_vz.iloc[0])) if len(touch) else None
    unpowered = df[df.phase == "hold"]
    tilt_cos = 1.0 - 2.0 * (unpowered.rocket_qx**2 + unpowered.rocket_qy**2)
    max_tilt = float(np.rad2deg(np.arccos(tilt_cos.clip(-1, 1))).max()) if len(unpowered) else None
    held = (
        bilateral is not None
        and transfer_at is not None
        and (hold.drone_thrust_N == 0).all()
        and loads.min().min() > 0.4 * weight
        and imbalance < 0.02 * weight
        and zrange < 0.001
        and hold.rocket_vz.abs().max() < 0.002
        and not df.ground_contact.any()
        and aligned_at is not None
        and descent_at is not None
        and close_at < descent_at < bilateral
        and aligned_at <= descent_at
        and descent_speed is not None
        and descent_speed < 0.13
        and touchdown_speed is not None
        and touchdown_speed < 0.07
        and max_tilt is not None
        and max_tilt < 0.1
        # Flight control tracks the shifted COM; retain body-origin errors as diagnostics.
        and com_xy_error < 0.035
        and com_z_error < 0.02
        and center_error < 0.012
    )
    summary = dict(
        held=bool(held),
        **run_settings,
        trajectory_profile="minimum_snap_7th_order" if planner == "min-snap" else "convex_socp_approach",
        planner_mode=planner,
        controller_prototype="drag_flat_se3",
        flight_tracking_frame="shifted_com",
        rotor_drag_coeff_inv_s=float(ROTOR_DRAG_COEFF),
        composite_inertia_kgm2=[float(x) for x in inertia],
        booster_mass_kg=float(model.body_mass[booster]),
        drone_mass_kg=float(model.body_mass[drone]),
        assembly_mass_kg=float(mass),
        weight_N=float(weight),
        start_offset_from_seat_m=(start_pos - SEAT).tolist(),
        hover_height_above_seat_m=float(STATION[2] - SEAT[2]),
        hover_stable_since_s=hover_since,
        arm_close_start_s=close_at,
        final_descent_start_s=descent_at,
        final_descent_max_down_speed_mps=descent_speed,
        first_contact_speed_mps=touchdown_speed,
        unpowered_max_tilt_deg=max_tilt,
        airborne_tracking_by_phase=flight_errors,
        arms_aligned_s=aligned_at,
        bilateral_contact_s=bilateral,
        transfer_start_s=transfer_at,
        thrust_off_s=(transfer_at + TRANSFER_DURATION if transfer_at is not None else None),
        dt_s=dt,
        hold_window_s=[HOLD_WINDOW, DURATION],
        force_filter_enabled=cfg.enabled,
        rail_site_axes=dict(x="toward arm tip", y="left up, right down", z="inboard"),
        max_flight_xy_error_m=xy_error,
        max_flight_z_error_m=z_error,
        max_com_xy_error_m=com_xy_error,
        max_com_z_error_m=com_z_error,
        hold_max_center_offset_m=center_error,
        hold_vertical_range_m=zrange,
        hold_max_abs_vz_mps=float(hold.rocket_vz.abs().max()),
        hold_max_weight_error_N=imbalance,
        hold_min_side_support_N=float(loads.min().min()),
        final_support_N=loads.iloc[-1].tolist(),
        final_thrust_N=float(df.drone_thrust_N.iloc[-1]),
        peak_support_N=df[["support_l_N", "support_r_N"]].max().tolist(),
        rotor_limit_N=MAX_ROTOR_N,
        peak_rotor_thrust_N=float(df[rotor_cols].max().max()),
        ground_contact=bool(df.ground_contact.any()),
        mujoco_version=mujoco.__version__,
    )
    if convex_traj is not None:
        summary["convex_guidance"] = convex_traj.summary_dict()
    summary.update(compute_seating_metrics(df, weight, HOLD_WINDOW))
    if addrs["slide_qpos"] is not None:
        summary.update(rail_stroke_metrics(df, hold))
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return bool(held)


run = run_drone_catch
