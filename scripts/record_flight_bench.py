"""Render 3D spatial trajectory scenes and dual-camera replay for free-flight benchmarks.

uv run python scripts/record_flight_bench.py
"""

from __future__ import annotations

import argparse
from pathlib import Path

from towercatch.flight import record_flight_benchmark, render_flight_scenes
from towercatch.rail.geometry import REPO_ROOT as ROOT


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bench-dir", type=Path, default=ROOT / "outputs" / "drone_benchmarks")
    parser.add_argument(
        "--payload",
        choices=("both", "with-booster", "bare-drone"),
        default="both",
    )
    parser.add_argument("--glb", type=Path, default=ROOT / "cad" / "exports" / "TowerCatch_parallel.glb")
    parser.add_argument(
        "--output",
        type=Path,
        default=ROOT / "outputs" / "drone_benchmarks" / "drone_bench.mp4",
    )
    parser.add_argument("--scenes-only", action="store_true")
    parser.add_argument("--font", default=None)
    args = parser.parse_args()

    target_dir = args.bench_dir
    if args.payload != "both":
        sub = "bare_drone" if args.payload == "bare-drone" else "with_booster"
        if (target_dir / sub / "Case_3_Nominal_DragFlatSE3" / "trajectory.csv").is_file():
            target_dir = target_dir / sub

    for scene in render_flight_scenes(target_dir, glb=args.glb, font=args.font):
        print(scene)
    if not args.scenes_only:
        output, preview = record_flight_benchmark(target_dir, args.glb, args.output, args.font)
        print(f"{output}\n{preview}")


if __name__ == "__main__":
    main()
