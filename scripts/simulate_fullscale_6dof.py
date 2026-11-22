"""Run full-scale 6-DOF convex guidance (LCvx+SCvx) and MuJoCo 4.0 contact catch."""

from __future__ import annotations

import sys

from towercatch.cli import main as cli_main


def main(argv: list[str] | None = None) -> int:
    args = sys.argv[1:] if argv is None else list(argv)
    return cli_main(["fullscale-6dof", *args])


if __name__ == "__main__":
    raise SystemExit(main())
