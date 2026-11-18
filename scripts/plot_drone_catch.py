"""Plot quadrotor delivery tracking, rotor thrusts, and rail load transfer."""

from __future__ import annotations

import argparse
from pathlib import Path

from towercatch._maniplot import DEFAULT_PRESET, VALID_PRESETS
from towercatch.rail.forces_plot import plot_drone_catch
from towercatch.rail.geometry import REPO_ROOT as ROOT

__all__ = ["plot_drone_catch"]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", type=Path, default=ROOT / "outputs/drone_demo/trajectory.csv")
    parser.add_argument("--output", type=Path, default=ROOT / "outputs/drone_demo/flight_and_forces.png")
    parser.add_argument("--preset", choices=VALID_PRESETS, default=DEFAULT_PRESET)
    args = parser.parse_args()
    for saved in plot_drone_catch(args.csv, args.output, preset=args.preset):
        print(saved)


if __name__ == "__main__":
    main()
