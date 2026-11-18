"""Run the standalone free-flight quadrotor controller ablation and robustness benchmark."""

from __future__ import annotations

import argparse
from pathlib import Path

from towercatch._maniplot import DEFAULT_PRESET, VALID_PRESETS
from towercatch.flight import run_drone_benchmarks
from towercatch.rail.geometry import REPO_ROOT as ROOT


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT / "outputs" / "drone_benchmarks")
    parser.add_argument("--dt", type=float, choices=(0.0005, 0.001, 0.002), default=0.001)
    parser.add_argument(
        "--payload",
        choices=("both", "with-booster", "bare-drone"),
        default="both",
    )
    parser.add_argument("--no-plot", action="store_true")
    parser.add_argument("--preset", choices=VALID_PRESETS, default=DEFAULT_PRESET)
    parser.add_argument("--render-scenes", action="store_true")
    parser.add_argument("--glb", type=Path, default=ROOT / "cad" / "exports" / "TowerCatch_parallel.glb")
    parser.add_argument("--font", default=None)
    args = parser.parse_args()
    table, saved = run_drone_benchmarks(
        args.out,
        dt=args.dt,
        payload=args.payload,
        make_plot=not args.no_plot,
        preset=args.preset,
        render_scenes=args.render_scenes,
        glb=args.glb,
        font=args.font,
    )
    print(table.to_string(index=False))
    print(f"Report: {args.out / 'summary.md'}")
    for path in saved:
        print(f"Figure: {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
