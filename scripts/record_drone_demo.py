"""Replay the rigid drone / booster capture recorded by simulate_drone_catch.py.

uv run python scripts/record_drone_demo.py
"""

from __future__ import annotations

import argparse
from pathlib import Path

from towercatch.rail.geometry import REPO_ROOT as ROOT
from towercatch.rail.replay import (
    DRONE_PHASES as PHASES,
    REFERENCE,
    add_airframe,
    project,
    record_drone_demo,
    record_drone_frames as record,
    rotor_angles,
)

__all__ = [
    "PHASES",
    "REFERENCE",
    "ROOT",
    "add_airframe",
    "project",
    "record",
    "record_drone_demo",
    "rotor_angles",
]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trajectory", type=Path, default=ROOT / "outputs/drone_demo/trajectory.csv")
    parser.add_argument("--glb", type=Path, default=ROOT / "cad/exports/TowerCatch_parallel.glb")
    parser.add_argument("--output", type=Path, default=ROOT / "assets/demo/drone_catch.mp4")
    parser.add_argument("--font")
    args = parser.parse_args()
    output, preview = record_drone_demo(args.trajectory, args.glb, args.output, args.font)
    print(f"{output}\n{preview}")


if __name__ == "__main__":
    main()
