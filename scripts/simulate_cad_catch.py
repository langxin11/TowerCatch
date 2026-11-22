"""Run the nominal CAD foot-on-rail capture, exporting the MJCF and measured trajectory."""

from __future__ import annotations

import argparse
from pathlib import Path

from towercatch.rail import geometry as cad
from towercatch.rail.geometry import MM, SIDES
from towercatch.rail.hoist_catch import (
    CLOSED,
    CLOSE_DURATION,
    CLOSE_START,
    DESCENT_SPEED,
    DT,
    START_GAP,
    WEIGHT,
    buffer_contact_loads,
    contact_loads,
    elem,
    make_model,
    mm,
    run,
    run_hoist_catch,
    smooth,
    vec,
)

ROOT = cad.REPO_ROOT

__all__ = [
    "CLOSED",
    "CLOSE_DURATION",
    "CLOSE_START",
    "DESCENT_SPEED",
    "DT",
    "MM",
    "ROOT",
    "SIDES",
    "START_GAP",
    "WEIGHT",
    "cad",
    "buffer_contact_loads",
    "contact_loads",
    "elem",
    "make_model",
    "mm",
    "run",
    "run_hoist_catch",
    "smooth",
    "vec",
]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT / "outputs" / "cad_demo")
    parser.add_argument("--dt", type=float, choices=(0.0005, 0.001, 0.002), default=DT)
    parser.add_argument("--rail-compliance", action="store_true")
    parser.add_argument("--descent-speed", type=float, default=0.2)
    parser.add_argument("--roll-offset-deg", type=float, default=0.0)
    parser.add_argument("--prebrake", action="store_true")
    args = parser.parse_args()
    return 0 if run_hoist_catch(
        args.out,
        args.dt,
        rail_compliance=args.rail_compliance,
        descent_speed_mps=args.descent_speed,
        roll_offset_deg=args.roll_offset_deg,
        prebrake=args.prebrake,
    ) else 1


if __name__ == "__main__":
    raise SystemExit(main())
