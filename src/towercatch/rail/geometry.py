"""Nominal dimensions of the lab-scale catch fittings and rails, in millimetres.

Loads ``cad/catch_geometry.py`` directly without mutating ``sys.path`` so the
CAD authoring module stays decoupled from the simulation package.
"""

from __future__ import annotations

import importlib.util
from pathlib import Path
from types import SimpleNamespace

REPO_ROOT = Path(__file__).resolve().parents[3]
CAD_GEOMETRY_PATH = REPO_ROOT / "cad" / "catch_geometry.py"

MM = 0.001
SIDES = (("left", 1), ("right", -1))

_FALLBACK_DEFAULTS = dict(
    SHELL_RADIUS=125.0,
    FIN_AXIS_Z=820.0,
    CATCH_RING_CENTER_Z=820.0 - 56.0,
    RAIL_TOP_Z=100.0,
    RAIL_HALF_WIDTH=22.0,
    HINGE_X=180.0,
    HINGE_OFFSET_Y=183.0,
    BOOSTER_X=1260.0,
    OPEN_ANGLE_RAD=0.35,
    BOOSTER_HEIGHT=2000.0,
    UPPER_STAGE_HEIGHT=1500.0,
    FULL_STACK_HEIGHT=3500.0,
    TOWER_HEIGHT=3650.0,
    CATCH_HEIGHT_FRACTION=0.75,
    HINGE_Z=0.75 * 3650.0 - 100.0,
    TOWER_CENTRE_X=-185.0,
    TOWER_BASE_WIDTH=880.0,
    COLUMN_PITCH=540.0,
    TOWER_BAY_COUNT=13,
    CATCH_FOOT_RADIUS=14.0,
    CATCH_FOOT_BOTTOM_Z=750.0,
    CATCH_FOOT_HEIGHT=24.0,
    CATCH_FOOT_OFFSET_Y=183.0,
    CATCH_BRACKET_WIDTH=36.0,
    CATCH_BRACKET_HEIGHT=20.0,
    RAIL_CENTER_X=1080.0,
    RAIL_FLAT_LENGTH=200.0,
    SEATED_BOOSTER_Z=(0.75 * 3650.0 - 100.0) + 100.0 - 750.0,
)


def _load_cad_geometry():
    if CAD_GEOMETRY_PATH.is_file():
        spec = importlib.util.spec_from_file_location("_towercatch_cad_geometry", CAD_GEOMETRY_PATH)
        if spec is not None and spec.loader is not None:
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            return module
    return SimpleNamespace(**_FALLBACK_DEFAULTS)


_cad = _load_cad_geometry()

SHELL_RADIUS: float = _cad.SHELL_RADIUS
FIN_AXIS_Z: float = _cad.FIN_AXIS_Z
CATCH_RING_CENTER_Z: float = _cad.CATCH_RING_CENTER_Z
RAIL_TOP_Z: float = _cad.RAIL_TOP_Z
RAIL_HALF_WIDTH: float = _cad.RAIL_HALF_WIDTH
HINGE_X: float = _cad.HINGE_X
HINGE_OFFSET_Y: float = _cad.HINGE_OFFSET_Y
BOOSTER_X: float = _cad.BOOSTER_X
OPEN_ANGLE_RAD: float = _cad.OPEN_ANGLE_RAD
BOOSTER_HEIGHT: float = _cad.BOOSTER_HEIGHT
UPPER_STAGE_HEIGHT: float = _cad.UPPER_STAGE_HEIGHT
FULL_STACK_HEIGHT: float = _cad.FULL_STACK_HEIGHT
TOWER_HEIGHT: float = _cad.TOWER_HEIGHT
CATCH_HEIGHT_FRACTION: float = _cad.CATCH_HEIGHT_FRACTION
HINGE_Z: float = _cad.HINGE_Z
TOWER_CENTRE_X: float = _cad.TOWER_CENTRE_X
TOWER_BASE_WIDTH: float = _cad.TOWER_BASE_WIDTH
COLUMN_PITCH: float = _cad.COLUMN_PITCH
TOWER_BAY_COUNT: int = _cad.TOWER_BAY_COUNT
CATCH_FOOT_RADIUS: float = _cad.CATCH_FOOT_RADIUS
CATCH_FOOT_BOTTOM_Z: float = _cad.CATCH_FOOT_BOTTOM_Z
CATCH_FOOT_HEIGHT: float = _cad.CATCH_FOOT_HEIGHT
CATCH_FOOT_OFFSET_Y: float = _cad.CATCH_FOOT_OFFSET_Y
CATCH_BRACKET_WIDTH: float = _cad.CATCH_BRACKET_WIDTH
CATCH_BRACKET_HEIGHT: float = _cad.CATCH_BRACKET_HEIGHT
RAIL_CENTER_X: float = _cad.RAIL_CENTER_X
RAIL_FLAT_LENGTH: float = _cad.RAIL_FLAT_LENGTH
SEATED_BOOSTER_Z: float = _cad.SEATED_BOOSTER_Z

__all__ = [
    "BOOSTER_HEIGHT",
    "BOOSTER_X",
    "CAD_GEOMETRY_PATH",
    "CATCH_BRACKET_HEIGHT",
    "CATCH_BRACKET_WIDTH",
    "CATCH_FOOT_BOTTOM_Z",
    "CATCH_FOOT_HEIGHT",
    "CATCH_FOOT_OFFSET_Y",
    "CATCH_FOOT_RADIUS",
    "CATCH_HEIGHT_FRACTION",
    "CATCH_RING_CENTER_Z",
    "COLUMN_PITCH",
    "FIN_AXIS_Z",
    "FULL_STACK_HEIGHT",
    "HINGE_OFFSET_Y",
    "HINGE_X",
    "HINGE_Z",
    "MM",
    "OPEN_ANGLE_RAD",
    "RAIL_CENTER_X",
    "RAIL_FLAT_LENGTH",
    "RAIL_HALF_WIDTH",
    "RAIL_TOP_Z",
    "REPO_ROOT",
    "SEATED_BOOSTER_Z",
    "SHELL_RADIUS",
    "SIDES",
    "TOWER_BASE_WIDTH",
    "TOWER_BAY_COUNT",
    "TOWER_CENTRE_X",
    "TOWER_HEIGHT",
    "UPPER_STAGE_HEIGHT",
]
