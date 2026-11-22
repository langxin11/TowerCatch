"""Export IEEE and/or Chinese Thesis figures from a persisted full-scale 6-DOF run directory."""

from __future__ import annotations

import sys

from towercatch.cli import main as cli_main


def main(argv: list[str] | None = None) -> int:
    args = sys.argv[1:] if argv is None else list(argv)
    return cli_main(["fullscale-plot", *args])


if __name__ == "__main__":
    raise SystemExit(main())
