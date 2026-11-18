"""Plot the CAD pin-on-rail run without resimulation or refiltering.

Run from the project root: uv run python scripts/plot_cad_forces.py
Uses only repository dependencies. Add --pdf to also export a vector PDF.
"""

from __future__ import annotations

import argparse
from pathlib import Path

from towercatch.rail.forces_plot import plot_cad_forces
from towercatch.rail.geometry import REPO_ROOT as ROOT

__all__ = ["plot_cad_forces"]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", type=Path, default=ROOT / "outputs/cad_demo/trajectory.csv")
    parser.add_argument("--output", type=Path, default=ROOT / "outputs/cad_demo/contact_forces.png")
    parser.add_argument("--pdf", action="store_true", help="Also export a vector PDF")
    args = parser.parse_args()
    plot_cad_forces(args.csv, args.output, export_pdf=args.pdf)


if __name__ == "__main__":
    main()
