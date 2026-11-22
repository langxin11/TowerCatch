"""Simulate a quadrotor delivering a rigidly mounted booster to the CAD catch rails."""

from __future__ import annotations

import argparse
from pathlib import Path

from towercatch.rail.drone_catch import (
    APPROACH_DURATION,
    CONTACT_COLS,
    DESCENT_DURATION,
    DISK_RADIUS,
    DRONE_MASS,
    DRONE_Z,
    DT,
    DURATION,
    HOLD_WINDOW,
    HOVER_DWELL,
    HUBS,
    MAX_ROTOR_N,
    MIXER_INV,
    POSE_COLS,
    ROTOR_DRAG_COEFF,
    SEAT,
    START,
    STATION,
    TRANSFER_DURATION,
    YAW_LEVERS,
    composite_inertia,
    flatness_feedforward,
    flight_control,
    make_drone_model,
    min_snap,
    quintic,
    reference,
    run,
    run_drone_catch,
)
from towercatch.rail.geometry import REPO_ROOT as ROOT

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
    "MAX_ROTOR_N",
    "MIXER_INV",
    "POSE_COLS",
    "ROOT",
    "ROTOR_DRAG_COEFF",
    "SEAT",
    "START",
    "STATION",
    "TRANSFER_DURATION",
    "YAW_LEVERS",
    "composite_inertia",
    "flatness_feedforward",
    "flight_control",
    "make_drone_model",
    "min_snap",
    "quintic",
    "reference",
    "run",
    "run_drone_catch",
]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT / "outputs" / "drone_demo")
    parser.add_argument("--dt", type=float, choices=(0.0005, 0.001, 0.002), default=DT)
    parser.add_argument("--planner", choices=("min-snap", "convex"), default="min-snap")
    parser.add_argument("--max-tilt-deg", type=float, default=12.0)
    parser.add_argument("--keepout-x", type=float, default=1.18)
    parser.add_argument("--rail-compliance", action="store_true")
    parser.add_argument("--compensator", choices=("none", "adaptive", "dob"), default="none")
    parser.add_argument("--disturbed", action="store_true")
    parser.add_argument("--motor-tau", type=float, default=0.0)
    args = parser.parse_args()
    return 0 if run(
        args.out,
        args.dt,
        planner=args.planner,
        max_tilt_deg=args.max_tilt_deg,
        keepout_x_m=args.keepout_x,
        rail_compliance=args.rail_compliance,
        compensator=args.compensator,
        disturbed=args.disturbed,
        motor_tau_s=args.motor_tau,
    ) else 1


if __name__ == "__main__":
    raise SystemExit(main())
