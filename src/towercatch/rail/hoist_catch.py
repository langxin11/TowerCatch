"""Nominal CAD foot-on-rail capture simulation with hoist load transfer."""

from __future__ import annotations

import json
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco
import numpy as np
import pandas as pd

from ..config import load_config
from ..filters import OneEuroFilter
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


def make_model(dt: float = DT) -> str:
    """Use millimetre CAD dimensions for geometry, SI for MuJoCo dynamics."""
    root = ET.Element("mujoco", model="CAD nominal catch")
    elem(root, "compiler", angle="radian", autolimits="true")
    elem(elem(root, "visual"), "global", offwidth="1920", offheight="1080")
    elem(
        root,
        "option",
        timestep=str(dt),
        gravity="0 0 -9.81",
        integrator="implicitfast",
        cone="elliptic",
        iterations="80",
    )
    default = elem(root, "default")
    elem(
        default,
        "geom",
        solref=".012 1",
        solimp=".95 .99 .001",
        friction=".7 .003 .001",
        condim="3",
        mass="0",
    )
    assets = elem(root, "asset")
    world = elem(root, "worldbody")
    elem(world, "geom", name="ground", type="plane", size="5 5 .1")
    actuators = elem(root, "actuator")
    for side, sign in SIDES:
        arm = elem(
            world,
            "body",
            name=f"arm_{side}",
            pos=mm((cad.HINGE_X, sign * cad.HINGE_OFFSET_Y, cad.HINGE_Z)),
        )
        elem(
            arm,
            "joint",
            name=f"hinge_{side}",
            type="hinge",
            axis=vec((0, 0, sign)),
            range="-.02 .65",
            damping="1",
            armature=".02",
        )
        # Equivalent 5 kg beam. The CAD truss is visualized separately.
        elem(arm, "inertial", pos=".72 0 0", mass="5", diaginertia=".012 .88 .88")
        elem(actuators, "motor", name=f"motor_{side}", joint=f"hinge_{side}", ctrlrange="-120 120")
        top, middle = cad.RAIL_TOP_Z, cad.RAIL_CENTER_X
        half = cad.RAIL_FLAT_LENGTH / 2
        # +X points to the tip; +Y points up on the left and down on the right.
        # MuJoCo derives +Z = +X cross +Y, so both +Z axes point inboard.
        elem(
            arm,
            "site",
            name=f"rail_frame_{side}",
            pos=mm((middle, 0, top)),
            xyaxes=f"1 0 0 0 0 {sign}",
            size="0.003",
        )
        elem(
            arm,
            "geom",
            name=f"seat_{side}",
            type="box",
            pos=mm((middle, 0, top - 6)),
            size=mm((half, cad.RAIL_HALF_WIDTH, 6)),
        )
        # Four CAD XZ section corners extruded across the 44 mm track width.
        for end, x_inner, x_outer in (
            ("entry", middle - half, middle - half - 120),
            ("exit", middle + half, middle + half + 130),
        ):
            name = f"ramp_{end}_{side}"
            vertices = [
                (x, y, z)
                for y in (-cad.RAIL_HALF_WIDTH, cad.RAIL_HALF_WIDTH)
                for x, z in ((x_inner, top - 12), (x_inner, top), (x_outer, top + 10), (x_outer, top - 2))
            ]
            elem(assets, "mesh", name=name, vertex=mm(np.ravel(vertices)))
            elem(arm, "geom", name=name, type="mesh", mesh=name)
        # Convex hull of the 65 mm high working face plus its flat backing.
        # The inboard circular arc is sampled across its height.
        radius = 100.0
        center = cad.SHELL_RADIUS - cad.HINGE_OFFSET_Y + radius
        vertices = []
        for x in (middle - 250, middle + 250):
            for z in np.linspace(-32.5, 32.5, 17):
                y = center - np.sqrt(radius**2 - z**2)
                vertices.append((x, sign * y, z))
            vertices.extend([(x, sign * (-35), -32.5), (x, sign * (-35), 32.5)])
        name = f"buffer_{side}"
        elem(assets, "mesh", name=name, vertex=mm(np.ravel(vertices)))
        elem(arm, "geom", name=name, type="mesh", mesh=name)
    booster = elem(
        world,
        "body",
        name="booster",
        pos=vec((cad.BOOSTER_X * MM, 0, cad.SEATED_BOOSTER_Z * MM + START_GAP)),
    )
    elem(booster, "freejoint", name="free")
    elem(booster, "inertial", pos="0 0 0", mass="12", diaginertia="4.05 4.05 .094")
    elem(booster, "geom", name="shell", type="cylinder", size=mm((cad.SHELL_RADIUS, cad.BOOSTER_HEIGHT / 2)))
    for side, sign in SIDES:
        z = cad.CATCH_FOOT_BOTTOM_Z + cad.CATCH_FOOT_HEIGHT / 2
        elem(
            booster,
            "geom",
            name=f"foot_{side}",
            type="cylinder",
            pos=mm((0, sign * cad.CATCH_FOOT_OFFSET_Y, z)),
            size=mm((cad.CATCH_FOOT_RADIUS, cad.CATCH_FOOT_HEIGHT / 2)),
        )
        reach = cad.CATCH_FOOT_OFFSET_Y + cad.CATCH_FOOT_RADIUS - cad.SHELL_RADIUS
        elem(
            booster,
            "geom",
            name=f"bracket_{side}",
            type="box",
            pos=mm(
                (
                    0,
                    sign * (cad.SHELL_RADIUS + reach / 2),
                    z + cad.CATCH_FOOT_HEIGHT / 2 + cad.CATCH_BRACKET_HEIGHT / 2,
                )
            ),
            size=mm((cad.CATCH_BRACKET_WIDTH / 2, reach / 2, cad.CATCH_BRACKET_HEIGHT / 2)),
        )
    ET.indent(root)
    return ET.tostring(root, encoding="unicode")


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


def run_hoist_catch(out_dir: Path, dt: float = DT) -> bool:
    out_dir = Path(out_dir)
    out_dir.mkdir(exist_ok=True, parents=True)
    xml_path = out_dir / "catch.xml"
    xml_path.write_text(make_model(dt), encoding="utf-8")
    m = mujoco.MjModel.from_xml_path(str(xml_path))
    d = mujoco.MjData(m)
    booster = m.body("booster").id
    feet = [m.geom(f"foot_{s}").id for s, _ in SIDES]
    rail_sites = [m.site(f"rail_frame_{s}").id for s, _ in SIDES]
    tracks = [{m.geom(f"{g}_{s}").id for g in ("seat", "ramp_entry", "ramp_exit")} for s, _ in SIDES]
    ground = m.geom("ground").id
    d.qpos[:2] = cad.OPEN_ANGLE_RAD
    d.qvel[4] = -DESCENT_SPEED
    filter_cfg = load_config().controller.force_filter
    support_filter = OneEuroFilter(filter_cfg)
    ready_since = transfer_at = None
    rows = []
    n_steps = round(5 / dt)
    for step in range(n_steps + 1):
        t = step * dt
        ref = cad.OPEN_ANGLE_RAD + (CLOSED - cad.OPEN_ANGLE_RAD) * smooth((t - CLOSE_START) / CLOSE_DURATION)
        d.ctrl[:] = np.clip(1650 * (ref - d.qpos[:2]) - 110 * d.qvel[:2], -120, 120)
        # Vertical simulated hoist supports the freely descending mass. Near the
        # seat leave 18% gravity preload, then unload after bilateral contact.
        gap = d.qpos[4] - cad.SEATED_BOOSTER_Z * MM
        hoist = WEIGHT * (1 - 0.18 * smooth((0.03 - gap) / 0.03))
        if transfer_at is not None:
            hoist = 0.82 * WEIGHT * (1 - smooth((t - transfer_at) / 0.9))
        d.xfrc_applied[booster, 2] = hoist
        mujoco.mj_forward(m, d)
        force, rail_force, rail_friction, grounded = contact_loads(m, d, feet, tracks, rail_sites, ground)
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
        elif t < CLOSE_START:
            phase = "approach"
        elif t < CLOSE_START + CLOSE_DURATION:
            phase = "closing"
        else:
            phase = "descent"
        rows.append(
            [
                t,
                *d.qpos[:2],
                *d.xpos[booster],
                *d.xquat[booster],
                *force,
                hoist,
                phase,
                grounded,
                d.qvel[4],
                *d.ctrl,
                *filtered,
                *rail_force.ravel(),
                *rail_friction.ravel(),
            ]
        )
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
    df = pd.DataFrame(rows, columns=columns)
    df.to_csv(out_dir / "trajectory.csv", index=False)
    tail = df[df.t >= 4]
    loads = tail[["support_l_N", "support_r_N"]]
    first = df[(df.support_l_N > 1) & (df.support_r_N > 1)]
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
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return held


run = run_hoist_catch
