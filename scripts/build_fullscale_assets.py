"""Generate full-scale procedural PBR textures, STL meshes, and MJCF into an explicit directory."""

from __future__ import annotations

import sys

from towercatch.cli import main as cli_main


def main(argv: list[str] | None = None) -> int:
    args = sys.argv[1:] if argv is None else list(argv)
    return cli_main(["build-fullscale-assets", *args])


if __name__ == "__main__":
    raise SystemExit(main())
