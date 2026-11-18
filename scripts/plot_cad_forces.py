"""Plot the CAD pin-on-rail run using maniplot publication standards."""

from __future__ import annotations

import argparse
from pathlib import Path

from towercatch._maniplot import DEFAULT_PRESET, VALID_PRESETS
from towercatch.rail.forces_plot import plot_cad_forces
from towercatch.rail.geometry import REPO_ROOT as ROOT

__all__ = ["plot_cad_forces"]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", type=Path, default=ROOT / "outputs/cad_demo/trajectory.csv")
    parser.add_argument("--output", type=Path, default=ROOT / "outputs/cad_demo/contact_forces.png")
    parser.add_argument("--preset", choices=VALID_PRESETS, default=DEFAULT_PRESET)
    parser.add_argument(
        "--pdf",
        action="store_true",
        help="Kept for CLI compatibility (PDF exported by default)",
    )
    args = parser.parse_args()
    for saved in plot_cad_forces(args.csv, args.output, export_pdf=True, preset=args.preset):
        print(saved)


if __name__ == "__main__":
    main()
