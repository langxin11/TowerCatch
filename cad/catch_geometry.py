"""Nominal dimensions of the lab-scale catch fittings and rails, in millimetres."""

SHELL_RADIUS = 125.0
FIN_AXIS_Z = 820.0       # relative to the booster centre
CATCH_RING_CENTER_Z = FIN_AXIS_Z - 56.0
RAIL_TOP_Z = 100.0        # relative to the arm hinge
RAIL_HALF_WIDTH = 22.0
HINGE_X = 180.0
HINGE_OFFSET_Y = 183.0
BOOSTER_X = 1260.0
OPEN_ANGLE_RAD = 0.35

# Compare vehicle length and tower height from a common zero datum. Only
# the first stage appears in recovery poses; the upper stage is a height reference.
BOOSTER_HEIGHT = 2000.0
UPPER_STAGE_HEIGHT = 1500.0
FULL_STACK_HEIGHT = BOOSTER_HEIGHT + UPPER_STAGE_HEIGHT
TOWER_HEIGHT = FULL_STACK_HEIGHT + 150.0
CATCH_HEIGHT_FRACTION = 0.75
HINGE_Z = CATCH_HEIGHT_FRACTION * TOWER_HEIGHT - RAIL_TOP_Z
TOWER_CENTRE_X = -185.0
TOWER_BASE_WIDTH = 880.0
COLUMN_PITCH = 540.0
TOWER_BAY_COUNT = 13

# Nominal vertical catch-foot and radial bracket dimensions.
CATCH_FOOT_RADIUS = 14.0
CATCH_FOOT_BOTTOM_Z = 750.0
CATCH_FOOT_HEIGHT = 24.0
CATCH_FOOT_OFFSET_Y = 183.0
CATCH_BRACKET_WIDTH = 36.0
CATCH_BRACKET_HEIGHT = 20.0
RAIL_CENTER_X = 1080.0
RAIL_FLAT_LENGTH = 200.0

SEATED_BOOSTER_Z = HINGE_Z + RAIL_TOP_Z - CATCH_FOOT_BOTTOM_Z
