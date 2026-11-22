"""Nominal CAD foot-on-rail capture simulation with hoist load transfer."""

from __future__ import annotations

import json
from collections.abc import Sequence
from pathlib import Path
from typing import Any
from xml.etree import ElementTree as ET

import mujoco
import numpy as np
import pandas as pd

from ..config import load_config
from ..filters import OneEuroFilter
from ..modules import SceneAssemblyConfig, compose_sim_spec, enrich_scene_xml
from . import geometry as cad
from .geometry import MM, SIDES

WEIGHT = 12.0 * 9.81
DT = 0.001
CLOSE_START = 0.35
CLOSE_DURATION = 1.15
CLOSED = 0.002  # parallel within 2.2 mm at the feet, no commanded shell squeeze
START_GAP = 0.44
DESCENT_SPEED = 0.2


def vec(values) -> str:
    return " ".join(f"{v:.10g}" for v in values)


def mm(values) -> str:
    return vec(np.asarray(values) * MM)


def elem(parent: ET.Element, tag: str, **attrs: str) -> ET.Element:
    return ET.SubElement(parent, tag, attrs)


def resolve_catch_addrs(model: mujoco.MjModel) -> dict[str, Any]:
    """Resolve catch joints and motors by name for rigid and compliant assemblies."""
    return {
        "hinge_qpos": [int(model.jnt_qposadr[model.joint(f"hinge_{s}").id]) for s, _ in SIDES],
        "hinge_dof": [int(model.jnt_dofadr[model.joint(f"hinge_{s}").id]) for s, _ in SIDES],
        "hinge_ctrl": [int(model.actuator(f"motor_{s}").id) for s, _ in SIDES],
        "free_qpos": int(model.jnt_qposadr[model.joint("free").id]),
        "free_dof": int(model.jnt_dofadr[model.joint("free").id]),
        "slide_qpos": (
            [int(model.jnt_qposadr[model.joint(f"rail_slide_{s}").id]) for s, _ in SIDES]
            if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "rail_slide_left") >= 0
            else None
        ),
        "rotor_ctrl": (
            [int(model.actuator(f"motor_rotor_{i}").id) for i in range(1, 5)]
            if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "motor_rotor_1") >= 0
            else []
        ),
    }


def catch_keyframe_qpos(
    model: mujoco.MjModel,
    hinge_angle: float,
    position: Sequence[float] | np.ndarray,
    *,
    slide_z: float = 0.0,
) -> np.ndarray:
    """Build a full keyframe in compiled joint order, including optional rail slides."""
    addrs = resolve_catch_addrs(model)
    qpos = model.qpos0.copy()
    qpos[addrs["hinge_qpos"]] = hinge_angle
    if addrs["slide_qpos"] is not None:
        qpos[addrs["slide_qpos"]] = slide_z
    free = addrs["free_qpos"]
    qpos[free : free + 3] = position
    qpos[free + 3 : free + 7] = [1.0, 0.0, 0.0, 0.0]
    return qpos


def rail_stroke_metrics(df: pd.DataFrame, tail: pd.DataFrame) -> dict[str, list[float]]:
    """Report positive compression magnitudes from signed slide displacements in mm."""
    cols = ["rail_slide_l_mm", "rail_slide_r_mm"]
    return {
        "rail_peak_stroke_mm": [float(max(0.0, -df[c].min())) for c in cols],
        "rail_steady_stroke_mm": [float(max(0.0, -tail[c].mean())) for c in cols],
    }


def make_model(
    dt: float = DT,
    *,
    xml_dir: Path | None = None,
    glb_path: Path | None = None,
    rail_compliance: bool = False,
) -> str:
    """Use millimetre CAD dimensions for geometry, SI for MuJoCo dynamics via MjSpec modules."""
    start = (cad.BOOSTER_X * MM, 0.0, cad.SEATED_BOOSTER_Z * MM + START_GAP)
    cfg = SceneAssemblyConfig(
        dt=dt,
        with_tower=True,
        with_quadrotor=False,
        with_booster=True,
        start_pos=start,
        model_name="CAD nominal catch",
        rail_compliance=rail_compliance,
    )
    xml_str = compose_sim_spec(cfg).to_xml()
    if xml_dir is None:
        return xml_str
    model = mujoco.MjModel.from_xml_string(xml_str)
    slide_z = 0.0
    seated_z = cad.SEATED_BOOSTER_Z * MM
    if rail_compliance:
        total_supported_mass = cfg.booster_mass
        slide_z = -min(
            cfg.rail_stroke_m,
            (0.6 + 0.5 * total_supported_mass) * 9.81 / cfg.rail_stiffness_Npm,
        )
        seated_z += slide_z - 0.0005
    seated = (cad.BOOSTER_X * MM, 0.0, seated_z)
    return enrich_scene_xml(
        xml_str,
        xml_dir=xml_dir,
        glb_path=glb_path,
        keyframes=[
            ("seated", catch_keyframe_qpos(model, CLOSED, seated, slide_z=slide_z)),
            ("approach", catch_keyframe_qpos(model, cad.OPEN_ANGLE_RAD, start)),
        ],
    )


def smooth(value):
    s = np.clip(value, 0, 1)
    return s * s * (3 - 2 * s)


def contact_loads(model, data, feet, tracks, rail_sites, ground):
    # Per rail, sum forces on its foot in world coordinates before changing basis.
    world_force = np.zeros((len(feet), 3))
    world_friction = np.zeros_like(world_force)
    grounded = False
    for i, c in enumerate(data.contact):
        pair = (c.geom1, c.geom2)
        grounded |= ground in pair
        for k, (foot, track) in enumerate(zip(feet, tracks)):
            if foot in pair and any(g in track for g in pair):
                wrench = np.zeros(6)
                mujoco.mj_contactForce(model, data, i, wrench)
                # Contact frame points from geom1 towards geom2.
                contact_axes = c.frame.reshape(3, 3)
                sign = 1 if c.geom2 == foot else -1
                world_force[k] += sign * (wrench[:3] @ contact_axes)
                world_friction[k] += sign * (wrench[1:3] @ contact_axes[1:])
    rail_force = np.empty_like(world_force)
    rail_friction = np.empty_like(world_friction)
    for k, site in enumerate(rail_sites):
        site_rotation = data.site_xmat[site].reshape(3, 3)
        rail_force[k] = site_rotation.T @ world_force[k]
        rail_friction[k] = site_rotation.T @ world_friction[k]
    return world_force[:, 2], rail_force, rail_friction, bool(grounded)


def buffer_contact_loads(
    model, data, shell_geom: int, buffer_geoms: list[int],
) -> tuple[np.ndarray, np.ndarray]:
    """Return each buffer's normal magnitude and upward friction on the shell (N)."""
    normal = np.zeros(2)
    upward_friction = np.zeros(2)
    for i, contact in enumerate(data.contact):
        pair = (contact.geom1, contact.geom2)
        if shell_geom not in pair:
            continue
        for k, buffer_geom in enumerate(buffer_geoms):
            if buffer_geom not in pair:
                continue
            wrench = np.zeros(6)
            mujoco.mj_contactForce(model, data, i, wrench)
            axes = contact.frame.reshape(3, 3)
            sign = 1 if contact.geom2 == shell_geom else -1
            normal[k] += max(0.0, wrench[0])
            world_friction = sign * (wrench[1:3] @ axes[1:])
            # Project only tangential friction: oblique normals can also have a Z component.
            upward_friction[k] += world_friction[2]
    return normal, upward_friction


def compute_seating_metrics(df: pd.DataFrame, weight: float, hold_start_s: float) -> dict:
    """Compute standardized foot-on-rail contact, roll tilt, and load-transfer summary metrics."""
    left_contact = df[df.support_l_N > 1.0]
    right_contact = df[df.support_r_N > 1.0]
    t_left = float(left_contact.t.iloc[0]) if len(left_contact) else None
    t_right = float(right_contact.t.iloc[0]) if len(right_contact) else None
    diff_ms = (
        float(abs(t_left - t_right) * 1000.0)
        if (t_left is not None and t_right is not None)
        else None
    )

    any_contact = (df.support_l_N > 0) | (df.support_r_N > 0)
    window = df.iloc[int(np.flatnonzero(any_contact)[0]) :] if any_contact.any() else df
    qw = window.rocket_qw.to_numpy()
    qx = window.rocket_qx.to_numpy()
    qy = window.rocket_qy.to_numpy()
    qz = window.rocket_qz.to_numpy()
    roll_deg = np.rad2deg(
        np.arctan2(np.abs(2.0 * (qw * qx - qy * qz)), 1.0 - 2.0 * (qx**2 + qy**2))
    )

    hold = df[df.t >= hold_start_s]
    load_fraction = (
        float((hold.support_l_N + hold.support_r_N).mean() / weight)
        if (len(hold) and weight > 0)
        else None
    )
    return {
        "pin_contact_time_left_s": t_left,
        "pin_contact_time_right_s": t_right,
        "pin_seating_time_diff_ms": diff_ms,
        "rail_vertical_force_peak_left": float(df.support_l_N.max()),
        "rail_vertical_force_peak_right": float(df.support_r_N.max()),
        "rocket_max_roll_tilt_deg": float(roll_deg.max()) if len(roll_deg) else None,
        "final_load_on_rails_fraction": load_fraction,
    }


def run_hoist_catch(
    out_dir: Path,
    dt: float = DT,
    *,
    rail_compliance: bool = False,
    descent_speed_mps: float = DESCENT_SPEED,
    roll_offset_deg: float = 0.0,
    prebrake: bool = False,
    prebrake_window_m: float = 0.045,
    prebrake_target_vz_mps: float = 0.08,
) -> bool:
    out_dir = Path(out_dir)
    out_dir.mkdir(exist_ok=True, parents=True)
    xml_path = out_dir / "catch.xml"
    xml_path.write_text(make_model(dt, xml_dir=out_dir, rail_compliance=rail_compliance), encoding="utf-8")
    m = mujoco.MjModel.from_xml_path(str(xml_path))
    d = mujoco.MjData(m)
    addrs = resolve_catch_addrs(m)
    booster = m.body("booster").id
    feet = [m.geom(f"foot_{s}").id for s, _ in SIDES]
    rail_sites = [m.site(f"rail_frame_{s}").id for s, _ in SIDES]
    tracks = [{m.geom(f"{g}_{s}").id for g in ("seat", "ramp_entry", "ramp_exit")} for s, _ in SIDES]
    ground = m.geom("ground").id
    shell = m.geom("shell").id
    buffers = [m.geom(f"buffer_{s}").id for s, _ in SIDES]
    d.qpos[addrs["hinge_qpos"]] = cad.OPEN_ANGLE_RAD
    d.qvel[addrs["free_dof"] + 2] = -descent_speed_mps
    if roll_offset_deg != 0.0:
        half_roll = np.deg2rad(roll_offset_deg) / 2.0
        free = addrs["free_qpos"]
        d.qpos[free + 3 : free + 7] = [np.cos(half_roll), np.sin(half_roll), 0.0, 0.0]
    filter_cfg = load_config().controller.force_filter
    support_filter = OneEuroFilter(filter_cfg)
    ready_since = transfer_at = None
    rail_contacted = prebrake_released = False
    prebrake_dissipated = 0.0
    prebrake_peak_normal = 0.0
    rows = []
    # Faster descents reach the seats sooner; finish closing before the feet pass them.
    close_scale = DESCENT_SPEED / max(DESCENT_SPEED, descent_speed_mps)
    close_start = CLOSE_START * close_scale
    close_duration = CLOSE_DURATION * close_scale
    n_steps = round(5 / dt)
    for step in range(n_steps + 1):
        t = step * dt
        ref = cad.OPEN_ANGLE_RAD + (CLOSED - cad.OPEN_ANGLE_RAD) * smooth((t - close_start) / close_duration)
        d.ctrl[addrs["hinge_ctrl"]] = np.clip(
            1650 * (ref - d.qpos[addrs["hinge_qpos"]]) - 110 * d.qvel[addrs["hinge_dof"]], -120, 120
        )
        # Vertical simulated hoist supports the freely descending mass. Near the
        # seat leave 18% gravity preload, then unload after bilateral contact.
        # mj_step integrates qpos after updating xpos; refresh the latter for this gap.
        mujoco.mj_kinematics(m, d)
        gap = d.xpos[booster, 2] - cad.SEATED_BOOSTER_Z * MM
        hoist = WEIGHT * (1 - 0.18 * smooth((0.03 - gap) / 0.03))
        if transfer_at is not None:
            hoist = 0.82 * WEIGHT * (1 - smooth((t - transfer_at) / 0.9))
        d.xfrc_applied[booster, 2] = hoist
        mujoco.mj_forward(m, d)
        force, rail_force, rail_friction, grounded = contact_loads(m, d, feet, tracks, rail_sites, ground)
        buffer_normal, buffer_friction = buffer_contact_loads(m, d, shell, buffers)
        vz = d.qvel[addrs["free_dof"] + 2]
        rail_contacted |= bool(np.any(force > 0.5))
        if not rail_contacted:
            prebrake_peak_normal = max(prebrake_peak_normal, float(buffer_normal.max()))
            if step < n_steps:
                prebrake_dissipated += float(buffer_friction.sum()) * max(0.0, -vz) * dt
        if prebrake:
            # Release is permanent: rail bounce must never restart shell squeezing.
            prebrake_released |= gap <= 0.003 or rail_contacted
            if t >= close_start + close_duration:
                ref = CLOSED
                if not prebrake_released and 0.003 < gap <= prebrake_window_m:
                    v_excess = max(0.0, -vz - prebrake_target_vz_mps)
                    f_buf = float(buffer_normal.mean())
                    f_buf_des = np.clip(90.0 * v_excess, 0.0, 50.0)
                    ref = np.clip(
                        0.0005 - 0.00009 * f_buf_des - 0.00005 * (f_buf_des - f_buf),
                        -0.010, CLOSED,
                    )
                d.ctrl[addrs["hinge_ctrl"]] = np.clip(
                    1650 * (ref - d.qpos[addrs["hinge_qpos"]])
                    - 110 * d.qvel[addrs["hinge_dof"]], -120, 120,
                )
        filtered = support_filter.update(force, dt)
        if transfer_at is None:
            if min(filtered) > 4 and min(force) > 4:
                if ready_since is None:
                    ready_since = t
                if t - ready_since >= 0.15:
                    transfer_at = t
            else:
                ready_since = None
        if transfer_at is not None:
            phase = "transfer" if t < transfer_at + 0.9 else "hold"
        elif min(force) > 0:
            phase = "seating"
        elif t < close_start:
            phase = "approach"
        elif t < close_start + close_duration:
            phase = "closing"
        else:
            phase = "descent"
        rows.append(
            [
                t,
                *d.qpos[addrs["hinge_qpos"]],
                *d.xpos[booster],
                *d.xquat[booster],
                *force,
                hoist,
                phase,
                grounded,
                d.qvel[addrs["free_dof"] + 2],
                *d.ctrl[addrs["hinge_ctrl"]],
                *filtered,
                *rail_force.ravel(),
                *rail_friction.ravel(),
                *buffer_normal,
                *buffer_friction,
            ]
        )
        if addrs["slide_qpos"] is not None:
            # Physical joint displacement: negative values mean rail compression.
            rows[-1].extend(d.qpos[addrs["slide_qpos"]] * 1000.0)
        if step < n_steps:
            mujoco.mj_step(m, d)
    columns = (
        "t q_l q_r rocket_x rocket_y rocket_z rocket_qw rocket_qx "
        "rocket_qy rocket_qz support_l_N support_r_N hoist_T phase "
        "ground_contact rocket_vz tau_l tau_r filtered_support_l_N filtered_support_r_N"
    ).split() + [
        f"rail_{side}_{quantity}_{axis}_N"
        for quantity in ("force", "friction")
        for side in ("l", "r")
        for axis in "xyz"
    ]
    columns += ["buffer_normal_l_N", "buffer_normal_r_N", "buffer_friction_l_N", "buffer_friction_r_N"]
    if addrs["slide_qpos"] is not None:
        columns += ["rail_slide_l_mm", "rail_slide_r_mm"]
    df = pd.DataFrame(rows, columns=columns)
    df.to_csv(out_dir / "trajectory.csv", index=False)
    tail = df[df.t >= 4]
    loads = tail[["support_l_N", "support_r_N"]]
    first = df[(df.support_l_N > 1) & (df.support_r_N > 1)]
    first_rail = df[(df.support_l_N > 0) | (df.support_r_N > 0)]
    zrange = float(tail.rocket_z.max() - tail.rocket_z.min())
    held = (
        len(first) > 0
        and transfer_at is not None
        and bool((tail.hoist_T == 0).all())
        and float(loads.min().min()) > 0.40 * WEIGHT
        and float((loads.sum(axis=1) - WEIGHT).abs().max()) < 0.02 * WEIGHT
        and zrange < 0.001
        and float(tail.rocket_vz.abs().max()) < 0.002
        and not df.ground_contact.any()
    )
    summary = dict(
        held=bool(held),
        rail_compliance_enabled=bool(rail_compliance),
        prebrake_enabled=bool(prebrake),
        first_rail_contact_speed_mps=(
            abs(float(first_rail.rocket_vz.iloc[0])) if len(first_rail) else None
        ),
        prebrake_peak_normal_N=prebrake_peak_normal,
        prebrake_dissipated_J=prebrake_dissipated,
        hold_buffer_max_normal_N=float(tail[["buffer_normal_l_N", "buffer_normal_r_N"]].max().max()),
        descent_speed_mps=float(descent_speed_mps),
        roll_offset_deg=float(roll_offset_deg),
        weight_N=WEIGHT,
        bilateral_contact_s=(float(first.t.iloc[0]) if len(first) else None),
        transfer_start_s=transfer_at,
        dt_s=dt,
        hold_window_s=[4, 5],
        force_filter_enabled=filter_cfg.enabled,
        rail_site_axes=dict(x="toward arm tip", y="left up, right down", z="inboard"),
        hold_max_abs_vz_mps=float(tail.rocket_vz.abs().max()),
        hold_max_weight_error_N=float((loads.sum(axis=1) - WEIGHT).abs().max()),
        hold_min_side_support_N=float(loads.min().min()),
        final_support_N=loads.iloc[-1].tolist(),
        peak_support_N=df[["support_l_N", "support_r_N"]].max().tolist(),
        hold_vertical_range_m=zrange,
        final_hoist_N=float(tail.hoist_T.iloc[-1]),
        ground_contact=bool(df.ground_contact.any()),
        mujoco_version=mujoco.__version__,
    )
    summary.update(compute_seating_metrics(df, WEIGHT, 4.0))
    if addrs["slide_qpos"] is not None:
        summary.update(rail_stroke_metrics(df, tail))
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return held


run = run_hoist_catch
