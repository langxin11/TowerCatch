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
    parser.add_argument("--no-plot", action="store_true")
    parser.add_argument("--preset", choices=VALID_PRESETS, default=DEFAULT_PRESET)
    args = parser.parse_args()
    table, saved = run_drone_benchmarks(
        args.out,
        dt=args.dt,
        make_plot=not args.no_plot,
        preset=args.preset,
    )
    print(table.to_string(index=False))
    print(f"Report: {args.out / 'summary.md'}")
    for path in saved:
        print(f"Figure: {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
