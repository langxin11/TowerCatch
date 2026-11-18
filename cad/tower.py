"""Fabricated lattice tower with dedicated carriage guides and locking racks (millimetres).

All pieces are in assembly/world coordinates.  The output intentionally retains
separate finishes and sensible fabricated groups for STEP assembly export.
"""
from __future__ import annotations

import math
import cadquery as cq

try:
    from .catch_geometry import (
        COLUMN_PITCH, TOWER_BASE_WIDTH, TOWER_BAY_COUNT, TOWER_CENTRE_X, TOWER_HEIGHT,
    )
except ImportError:
    from catch_geometry import (
        COLUMN_PITCH, TOWER_BASE_WIDTH, TOWER_BAY_COUNT, TOWER_CENTRE_X, TOWER_HEIGHT,
    )

CHARCOAL = "#303A43"
FRAME = "#607F91"
EDGE = "#91A9B6"
STEEL = "#B8C4CC"
DARK = "#202A32"
ACCENT = "#D6A552"


def _box(x, y, z, dx, dy, dz):
    return cq.Workplane("XY").box(dx, dy, dz).translate((x, y, z)).val()


def _compound(shapes):
    return cq.Compound.makeCompound(shapes)


def _bolt(x, y, z, radius=6, height=6):
    return cq.Workplane("XY").polygon(6, radius * 2).extrude(height).translate((x, y, z)).val()


def _tube(x, y, z, dx, dy, dz, wall=3):
    return cq.Workplane("XY").rect(dx, dy).rect(dx-2*wall, dy-2*wall).extrude(dz).translate((x,y,z)).val()


def _v_bay(half_pitch, height, chord_height):
    """One front-face bay, centered on its lower chord; +Y points into the mast."""
    post_edge = half_pitch - 22
    apex = chord_height / 2
    slope = (height - 18 - apex) / post_edge
    brace_width, depth = 32, 24
    # The specified width is perpendicular to the leg. The saw cuts are vertical.
    half_cut = brace_width * math.hypot(1, slope) / 2
    knee_end, corner_end = 40, post_edge - 40

    def axis_z(x):
        return apex + abs(x) * slope

    def strip(x):
        return axis_z(x) - half_cut, axis_z(x) + half_cut

    def prism(points, back=depth/2, thickness=depth):
        return cq.Workplane("XZ", origin=(0,back,0)).polyline(points).close().extrude(thickness).val()

    def knee_profile(x):
        low, high = strip(x)
        return [(-24,apex),(24,apex),(x,low),(x,high),(x-6,high+3),
                (0,apex+40),(-x+6,high+3),(-x,high),(-x,low)]

    def corner_profile(x):
        low, high = strip(x)
        top = height - chord_height/2
        return [(x,low),(x,high),(corner_end+8,top),(post_edge,top),
                (post_edge,top-44),(corner_end+14,strip(corner_end)[0]+1)]

    knee_low, knee_high = strip(knee_end)
    corner_low, corner_high = strip(corner_end)
    leg = prism([(knee_end,knee_low),(corner_end,corner_low),
                 (corner_end,corner_high),(knee_end,knee_high)])
    # A four-millimetre face plate continues over the tips of the beams.
    # The core seats between them; the plate sits on their outward faces.
    plate = 4
    knee = prism(knee_profile(knee_end)).fuse(prism(knee_profile(knee_end+15), -depth/2, plate)).clean()
    corner = (
        prism(corner_profile(corner_end))
        .fuse(prism(corner_profile(corner_end - 15), -depth / 2, plate))
        .clean()
    )

    heads = []
    for x,z in ((23,axis_z(23)+2), (48,axis_z(48)),
                (corner_end-7,axis_z(corner_end-7)), (post_edge-11,height-36)):
        for sign in (-1, 1):
            heads.append(_bolt(0,0,0,4.5,4).rotate((0,0,0),(1,0,0),90)
                         .translate((sign*x,-depth/2-plate,z)))
    return [leg, leg.mirror("YZ")], [knee, corner, corner.mirror("YZ")], heads


def tower_parts():
    """Yield ``(unique_name, cadquery shape, #RRGGBB)`` for the fixed tower."""
    # A square mast and square foundation share the centre (-185, 0).
    # Identical rotated face modules retain fourfold symmetry above the base.
    cx, pitch = TOWER_CENTRE_X, COLUMN_PITCH
    half = pitch / 2
    columns = [(cx + x, y) for x in (-half, half) for y in (-half, half)]

    def copies(shape):
        return [shape.rotate((cx, 0, 0), (cx, 0, 1), angle)
                for angle in (0, 90, 180, 270)]

    # Closed 880 mm square perimeter; inset cross members support both the
    # four mast feet and distribute the guide and lattice reactions.
    yield "tower_base_rails", _compound(
        [_tube(cx, 0, 0, TOWER_BASE_WIDTH, TOWER_BASE_WIDTH, 58, wall=70)] +
        copies(_box(cx, -270, 29, 740, 54, 58))
    ), CHARCOAL
    yield "tower_base_top_plates", _compound(
        [_tube(cx, 0, 58, TOWER_BASE_WIDTH, TOWER_BASE_WIDTH, 8, wall=70)] +
        [_box(x, y, 64, 110, 110, 12) for x, y in columns]
    ), EDGE
    yield "tower_leveling_pads", _compound([
        cq.Solid.makeCylinder(28, 10, cq.Vector(cx+x, y, 0))
        for x in (-395,395) for y in (-395,395)
    ]), DARK
    yield "tower_anchor_hardware", _compound([
        _bolt(x+dx,y+dy,70,7,8) for x,y in columns
        for dx in (-38,38) for dy in (-38,38)
    ]), STEEL

    yield "tower_rhs_columns", _compound([
        _tube(x,y,70,44,44,TOWER_HEIGHT-76) for x,y in columns
    ]), FRAME
    # Equally spaced, identical square lattice bays on all four faces.
    bay_height = (TOWER_HEIGHT - 140) / TOWER_BAY_COUNT
    levels = [100 + i*bay_height for i in range(TOWER_BAY_COUNT+1)]
    chord_height = 24
    yield "tower_horizontal_rings", _compound([
        member for z in levels
        for member in copies(_box(cx,-half,z,pitch-44,32,chord_height))
    ]), FRAME
    legs, gussets, fasteners = _v_bay(half, bay_height, chord_height)
    # Seat each V 4 mm toward the mast interior. Its core stays on the chord
    # and the outward bolt heads clear the swept envelope of the hinge hubs.
    brace_face_y = -half + 4
    for name, parts, color in (("tower_diagonal_braces", legs, "#77868D"),
                               ("tower_joint_tabs", gussets, "#B3BDC2"),
                               ("tower_joint_fasteners", fasteners, DARK)):
        yield name, _compound([copy for z in levels[:-1] for part in parts
                               for copy in copies(part.translate((cx,brace_face_y,z)))]), color
    # Continuous square cap with an open centre and no doubled corner faces.
    crown = _tube(cx, 0, TOWER_HEIGHT-6, pitch+64, pitch+64, 6, wall=64)
    assert math.isclose(crown.BoundingBox().zmax, TOWER_HEIGHT, abs_tol=1e-7)
    yield "tower_crown", crown, CHARCOAL

    # Dedicated fixed guide/rack system; the wrap carriage moves independently.
    try:
        from .carriage import fixed_guide_parts
    except ImportError:
        from carriage import fixed_guide_parts
    yield from fixed_guide_parts()
