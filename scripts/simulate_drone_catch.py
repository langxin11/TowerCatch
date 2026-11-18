"""Simulate a quadrotor delivering a rigidly mounted booster to the CAD catch rails."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco
import numpy as np
import pandas as pd

from simulate_cad_catch import (
    CLOSED,
    CLOSE_DURATION,
    DT,
    MM,
    ROOT,
    SIDES,
    cad,
    contact_loads,
    elem,
    make_model,
    smooth,
    vec,
)
from towercatch.config import load_config
from towercatch.filters import OneEuroFilter

DRONE_MASS = 4.0
DRONE_Z = 1.12
HUBS = 0.52 * np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]])
DISK_RADIUS = 0.27
YAW_LEVERS = np.array([0.018, -0.018, 0.018, -0.018])
MAX_ROTOR_N = 65.0
# Rows map rotor thrust to collective force, roll, pitch and yaw moment.
MIXER_INV = np.linalg.inv(np.vstack((np.ones(4), HUBS[:, 1], -HUBS[:, 0], YAW_LEVERS)))
SEAT = np.array([cad.BOOSTER_X * MM, 0.0, cad.SEATED_BOOSTER_Z * MM])
START = SEAT + [1.65, 0.22, 2.4]
STATION = SEAT + [0, 0, 0.42]
APPROACH_DURATION = 6.4
HOVER_DWELL = 0.65
DESCENT_DURATION = 7.0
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


def make_drone_model(dt=DT):
    root = ET.fromstring(make_model(dt))
    root.set("model", "Quadrotor CAD catch")
    booster = root.find(".//body[@name='booster']")
    booster.set("pos", vec(START))
    drone = elem(booster, "body", name="drone", pos=vec((0, 0, DRONE_Z)))
    elem(drone, "inertial", pos="0 0 0", mass=str(DRONE_MASS), diaginertia=".42 .42 .78")
    elem(drone, "geom", name="drone_hub", type="box", size=".18 .15 .06", rgba=".14 .2 .26 1")
    elem(drone, "geom", name="mount", type="cylinder", pos="0 0 -.08", size=".07 .08")
    for i, ((x, y), drag) in enumerate(zip(HUBS, YAW_LEVERS), 1):
        hub = (x, y, 0.03)
        name = f"rotor_{i}"
        elem(
            drone,
            "geom",
            name=f"boom_{i}",
            type="capsule",
            fromto="0 0 0 " + vec(hub),
            size=".027",
            rgba=".2 .3 .4 1",
        )
        elem(
            drone,
            "geom",
            name=f"disk_{i}",
            type="cylinder",
            pos=vec(hub),
            size=vec((DISK_RADIUS, 0.004)),
            rgba=".25 .55 .65 .45",
            contype="0",
            conaffinity="0",
        )
        elem(drone, "site", name=name, pos=vec(hub), size=".01")
        elem(
            root.find("actuator"),
            "motor",
            name=f"motor_{name}",
            site=name,
            gear=vec((0, 0, 1, 0, 0, drag)),
            ctrlrange=vec((0, MAX_ROTOR_N)),
        )
    ET.indent(root)
    return ET.tostring(root, encoding="unicode")


def quintic(t, duration):
    s = np.clip(t / duration, 0.0, 1.0)
    return np.array(
        [
            s**3 * (10 - 15 * s + 6 * s * s),
            30 * s * s * (1 - s) ** 2 / duration,
            60 * s * (1 - s) * (1 - 2 * s) / duration**2,
        ]
    )


def reference(t, descent_at):
    if descent_at is None:
        origin, delta = START, STATION - START
        profile = quintic(t, APPROACH_DURATION)
    else:
        # Keep lateral position fixed while approaching a small contact preload.
        origin, delta = STATION, SEAT - STATION - [0, 0, 0.035]
        profile = quintic(t - descent_at, DESCENT_DURATION)
    position, velocity, acceleration = profile[:, None] * delta
    return origin + position, velocity, acceleration


def flight_control(data, booster, mass, target, velocity, acceleration):
    rot = data.xmat[booster].reshape(3, 3)
    offset = np.array([0.0, 0.0, DRONE_Z * DRONE_MASS / mass])
    pos = data.xpos[booster] + rot @ offset - offset
    com_velocity = data.qvel[2:5] + rot @ np.cross(data.qvel[5:8], offset)
    desired_acc = (
        acceleration
        + [0, 0, 9.81]
        + [4.0, 4.0, 14.0] * (target - pos)
        + [3.8, 3.8, 6.0] * (velocity - com_velocity)
    )
    desired_up = desired_acc / np.linalg.norm(desired_acc)
    desired_y = np.cross(desired_up, [1, 0, 0])
    desired_y /= np.linalg.norm(desired_y)
    desired_rot = np.column_stack((np.cross(desired_y, desired_up), desired_y, desired_up))
    skew = rot.T @ desired_rot - desired_rot.T @ rot
    attitude_err = 0.5 * np.array([skew[2, 1], skew[0, 2], skew[1, 0]])
    moment = [500.0, 500.0, 12.0] * attitude_err - [100.0, 100.0, 4.0] * data.qvel[5:8]
    collective = mass * np.dot(desired_acc, rot[:, 2])
    return np.clip(MIXER_INV @ np.r_[collective, moment], 0.0, MAX_ROTOR_N)


def run(out_dir, dt=DT):
    out_dir.mkdir(parents=True, exist_ok=True)
    xml = out_dir / "catch.xml"
    xml.write_text(make_drone_model(dt), encoding="utf-8")
    model = mujoco.MjModel.from_xml_path(str(xml))
    data = mujoco.MjData(model)
    booster = model.body("booster").id
    drone = model.body("drone").id
    mass = model.body_subtreemass[booster]
    weight = mass * 9.81
    feet = [model.geom(f"foot_{s}").id for s, _ in SIDES]
    sites = [model.site(f"rail_frame_{s}").id for s, _ in SIDES]
    tracks = [{model.geom(f"{g}_{s}").id for g in ("seat", "ramp_entry", "ramp_exit")} for s, _ in SIDES]
    ground = model.geom("ground").id
    cfg = load_config().controller.force_filter
    support_filter = OneEuroFilter(cfg)
    close_at = hover_since = descent_at = ready_since = transfer_at = release_thrust = None
    data.qpos[:2] = cad.OPEN_ANGLE_RAD
    rows = []
    steps = round(DURATION / dt)
    for step in range(steps + 1):
        t = step * dt
        mujoco.mj_forward(model, data)
        if close_at is None and t >= APPROACH_DURATION:
            # Require a measured stable hover above the seats before moving the arms.
            at_station = (
                np.linalg.norm(data.xpos[booster] - STATION) < 0.018
                and np.linalg.norm(data.qvel[2:5]) < 0.025
                and data.xmat[booster, 8] > np.cos(np.deg2rad(1.0))
            )
            if at_station:
                hover_since = t if hover_since is None else hover_since
                if t - hover_since >= HOVER_DWELL:
                    close_at = t
            else:
                hover_since = None
        if close_at is not None and descent_at is None and np.max(np.abs(data.qpos[:2] - CLOSED)) < 0.003:
            descent_at = t
        progress = 0.0 if close_at is None else (t - close_at) / CLOSE_DURATION
        angle = cad.OPEN_ANGLE_RAD + (CLOSED - cad.OPEN_ANGLE_RAD) * smooth(progress)
        data.ctrl[:2] = np.clip(1650 * (angle - data.qpos[:2]) - 110 * data.qvel[:2], -120, 120)
        target, velocity, acceleration = reference(t, descent_at)
        if transfer_at is None:
            data.ctrl[2:] = flight_control(data, booster, mass, target, velocity, acceleration)
        else:
            data.ctrl[2:] = release_thrust * (1 - smooth((t - transfer_at) / TRANSFER_DURATION))
        mujoco.mj_forward(model, data)
        force, rail_force, friction, grounded = contact_loads(model, data, feet, tracks, sites, ground)
        filtered = support_filter.update(force, dt)
        if transfer_at is None:
            if min(force) > 2.0 and min(filtered) > 2.0:
                ready_since = t if ready_since is None else ready_since
                if t - ready_since >= 0.15:
                    transfer_at = t
                    release_thrust = data.ctrl[2:].copy()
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
        rows.append(
            [
                t,
                *data.qpos[:2],
                *data.xpos[booster],
                *data.xquat[booster],
                *force,
                0.0,
                phase,
                grounded,
                data.qvel[4],
                *data.ctrl[:2],
                *filtered,
                *rail_force.ravel(),
                *friction.ravel(),
                *data.xpos[drone],
                *target,
                sum(data.actuator_force[2:]),
                *data.actuator_force[2:],
            ]
        )
        if step < steps:
            mujoco.mj_step(model, data)
    columns = (
        "t q_l q_r " + POSE_COLS + " support_l_N support_r_N hoist_T phase ground_contact "
        "rocket_vz tau_l tau_r filtered_support_l_N filtered_support_r_N"
    ).split()
    columns += CONTACT_COLS + "drone_x drone_y drone_z ref_x ref_y ref_z drone_thrust_N".split()
    columns += [f"rotor_{i}_N" for i in range(1, 5)]
    df = pd.DataFrame(rows, columns=columns)
    df.to_csv(out_dir / "trajectory.csv", index=False)
    first = df[(df.support_l_N > 1) & (df.support_r_N > 1)]
    bilateral = float(first.t.iloc[0]) if len(first) else None
    airborne = df[(df.support_l_N.abs() + df.support_r_N.abs()).cumsum() == 0]
    aligned = df[(df.q_l < 0.005) & (df.q_r < 0.005)]
    aligned_at = float(aligned.t.iloc[0]) if len(aligned) else None
    err = airborne[["rocket_" + a for a in "xyz"]].values - airborne[["ref_" + a for a in "xyz"]].values
    xy_error = float(np.linalg.norm(err[:, :2], axis=1).max())
    z_error = float(np.abs(err[:, 2]).max())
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
        and xy_error < 0.035
        and z_error < 0.02
        and center_error < 0.012
    )
    summary = dict(
        held=bool(held),
        booster_mass_kg=float(model.body_mass[booster]),
        drone_mass_kg=float(model.body_mass[drone]),
        assembly_mass_kg=float(mass),
        weight_N=float(weight),
        start_offset_from_seat_m=(START - SEAT).tolist(),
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
        hold_max_center_offset_m=center_error,
        hold_vertical_range_m=zrange,
        hold_max_abs_vz_mps=float(hold.rocket_vz.abs().max()),
        hold_max_weight_error_N=imbalance,
        hold_min_side_support_N=float(loads.min().min()),
        final_support_N=loads.iloc[-1].tolist(),
        final_thrust_N=float(df.drone_thrust_N.iloc[-1]),
        peak_support_N=df[["support_l_N", "support_r_N"]].max().tolist(),
        rotor_limit_N=MAX_ROTOR_N,
        peak_rotor_thrust_N=float(df[columns[-4:]].max().max()),
        ground_contact=bool(df.ground_contact.any()),
        mujoco_version=mujoco.__version__,
    )
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return bool(held)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT / "outputs" / "drone_demo")
    parser.add_argument("--dt", type=float, choices=(0.0005, 0.001, 0.002), default=DT)
    args = parser.parse_args()
    raise SystemExit(0 if run(args.out, args.dt) else 1)
