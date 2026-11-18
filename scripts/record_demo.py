"""Record a two-camera CAD replay of the measured MuJoCo pin-and-rail catch.

From the project root run:
    uv run python scripts/simulate_cad_catch.py
    uv run python scripts/record_demo.py

FFmpeg and a Chinese font are required. The CAD source is the project's seated
assembly export (cad/exports/TowerCatch_parallel.glb).
"""

from __future__ import annotations

import argparse
from pathlib import Path

from towercatch.rail.geometry import REPO_ROOT as ROOT
from towercatch.rail.replay import (
    FPS,
    HEIGHT,
    HOIST_PHASES as PHASES,
    INK,
    MUTE,
    PAPER,
    TEAL,
    WIDTH,
    camera,
    cjk_font,
    concrete_texture,
    make_scene,
    record_hoist_demo,
    record_hoist_frames as record,
)

__all__ = [
    "FPS",
    "HEIGHT",
    "INK",
    "MUTE",
    "PAPER",
    "PHASES",
    "ROOT",
    "TEAL",
    "WIDTH",
    "camera",
    "cjk_font",
    "concrete_texture",
    "make_scene",
    "record",
    "record_hoist_demo",
]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trajectory", type=Path, default=ROOT / "outputs/cad_demo/trajectory.csv")
    parser.add_argument("--glb", type=Path, default=ROOT / "cad/exports/TowerCatch_parallel.glb")
    parser.add_argument("--output", type=Path, default=ROOT / "assets/demo/towercatch.mp4")
    parser.add_argument("--font")
    args = parser.parse_args()
    output, preview = record_hoist_demo(args.trajectory, args.glb, args.output, args.font)
    print(f"{output}\n{preview}")


if __name__ == "__main__":
    main()
