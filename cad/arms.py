"""Editable catch-arm fabrication parts; dimensions are millimetres.

Hinge origin is (0, 0, 0); the beam points along +X.  The upward bearing rail receives a booster lug from above.
"""

import math

import cadquery as cq

try:
    from .catch_geometry import (
        BOOSTER_X, HINGE_OFFSET_Y, HINGE_X, RAIL_CENTER_X, RAIL_FLAT_LENGTH,
        RAIL_HALF_WIDTH, RAIL_TOP_Z, SHELL_RADIUS,
    )
except ImportError:
    from catch_geometry import (
        BOOSTER_X, HINGE_OFFSET_Y, HINGE_X, RAIL_CENTER_X, RAIL_FLAT_LENGTH,
        RAIL_HALF_WIDTH, RAIL_TOP_Z, SHELL_RADIUS,
    )


BUFFER_LENGTH = 500.0
BUFFER_HEIGHT = 65.0
BUFFER_RADIUS = 100.0
BUFFER_THICKNESS = 10.0
BUFFER_BACKING_THICKNESS = 6.0


def _box(x, y, z, center):
    return cq.Workplane("XY").box(x, y, z).translate(center)


def _xz_plate(points, thickness):
    return cq.Workplane("XZ").polyline(points).close().extrude(thickness / 2, both=True)


def _buffer_strip(front_radius, back_radius):
    """Constant YZ circular section, extruded along the arm's X direction.

    The working face is convex toward the vehicle.  At Z=0 it is tangent
    to the vehicle's side for every longitudinal position along the strip.
    Smaller concentric radii put all cassette material behind that face.
    """
    center_y = SHELL_RADIUS - HINGE_OFFSET_Y + BUFFER_RADIUS
    half_height = BUFFER_HEIGHT / 2

    def y_at(radius, z):
        return center_y - math.sqrt(radius ** 2 - z ** 2)

    return (cq.Workplane("YZ")
            .moveTo(y_at(front_radius, -half_height), -half_height)
            .threePointArc((center_y - front_radius, 0),
                           (y_at(front_radius, half_height), half_height))
            .lineTo(y_at(back_radius, half_height), half_height)
            .threePointArc((center_y - back_radius, 0),
                           (y_at(back_radius, -half_height), -half_height))
            .close().extrude(BUFFER_LENGTH)
            .translate((BOOSTER_X - HINGE_X - BUFFER_LENGTH / 2, 0, 0)))


def arm_parts(side):
    """Yield individually exportable (name, solid, hex colour) tuples.

    The flat wear seat transfers vertical lug load through two elastomer
    supports and transverse saddles directly into the beam web and chords.
    """
    if side not in ("left", "right"):
        raise ValueError("side must be 'left' or 'right'")

    def part(name, shape, color):
        if side == "right":
            shape = shape.mirror("XZ")
        return f"{side}_{name}", shape, color

    # Welded tapered I-section: web windows leave substantial continuous
    # upper/lower chords, and solid material at the hinge and pad load nodes.
    outline = [(38, -48), (140, -86), (620, -78), (1450, -50),
               (1450, 50), (620, 78), (140, 86), (38, 72)]
    web = _xz_plate(outline, 12)
    windows = [
        [(190, -45), (400, -43), (430, -22), (430, 22), (400, 43), (190, 45)],
        [(475, -39), (685, -34), (710, -17), (710, 17), (685, 34), (475, 39)],
        [(755, -30), (950, -24), (976, -12), (976, 12), (950, 24), (755, 30)],
        [(1020, -22), (1200, -17), (1220, -8), (1220, 8), (1200, 17), (1020, 22)],
    ]
    for window in windows:
        web = web.cut(_xz_plate(window, 20))
    # Relief around the stationary drive nose below the thrust datum.
    # The web root otherwise clips the r45 interface at its tapered underside.
    web = web.cut(cq.Workplane("XY").workplane(offset=-150).circle(46).extrude(100))
    yield part("perforated_structural_web", web, "#D99827")

    top = [(100, 76), (620, 68), (1450, 40), (1450, 50), (620, 78), (140, 86), (100, 82)]
    bottom = [(100, -70), (140, -86), (620, -78), (1450, -50),
              (1450, -40), (620, -68), (140, -76), (100, -62)]
    yield part("upper_chord", _xz_plate(top, 64), "#E4A735")
    yield part("lower_chord", _xz_plate(bottom, 64), "#B97B1D")

    # Annular rotating hub terminates at the housing's Z=-50 top datum.
    hub = cq.Workplane("XY").workplane(offset=-48).circle(79).circle(32).extrude(126)
    yield part("hinge_hub", hub, "#38454C")
    washer = cq.Workplane("XY").workplane(offset=-50).circle(76).circle(32).extrude(2)
    yield part("thrust_bearing_ring", washer, "#B8C1C4")
    cap = cq.Workplane("XY").workplane(offset=78).circle(70).circle(32).extrude(9)
    yield part("hub_retainer", cap, "#A9B4BA")
    for i in range(6):
        angle = math.radians(i * 60)
        x, y = 53 * math.cos(angle), 53 * math.sin(angle)
        bolt = cq.Workplane("XY").workplane(offset=87).center(x, y).polygon(6, 13).extrude(6)
        yield part(f"hub_bolt_{i + 1:02}", bolt, "#68767E")

    # Replaceable upward-facing steel rail. Its centre is free of fasteners:
    # The descending foot bears on the uninterrupted flat between both ramps.
    top_z = RAIL_TOP_Z
    half_width = RAIL_HALF_WIDTH
    inner_entry = RAIL_CENTER_X - RAIL_FLAT_LENGTH / 2
    inner_exit = RAIL_CENTER_X + RAIL_FLAT_LENGTH / 2
    outer_entry, outer_exit = inner_entry - 120, inner_exit + 130
    seat = _box(RAIL_FLAT_LENGTH, 2 * half_width, 12, (RAIL_CENTER_X, 0, top_z - 6))
    seat_bb = seat.val().BoundingBox()
    assert abs(seat_bb.zmax - RAIL_TOP_Z) < 1e-7
    assert abs(seat_bb.ymin + RAIL_HALF_WIDTH) < 1e-7
    yield part("bearing_rail", seat, "#B8C4CC")
    # Outer ends stand 10 mm above the seat: both shallow faces descend
    # inward so gravity guides the lug toward the central flat trough.
    for label, points in (
        ("entry", [(outer_entry, top_z - 2), (inner_entry, top_z - 12),
                   (inner_entry, top_z), (outer_entry, top_z + 10)]),
        ("exit", [(inner_exit, top_z - 12), (outer_exit, top_z - 2),
                  (outer_exit, top_z + 10), (inner_exit, top_z)]),
    ):
        yield part(f"{label}_guide_ramp", _xz_plate(points, 2 * half_width), "#91A9B6")
    # The saddles reach the tapered upper chord; elastomer layers are captured
    # under the rail rather than presented as obsolete lateral squeeze pads.
    for i, x in enumerate((inner_entry + 20, inner_exit - 20), 1):
        beam_top = 78 - (x - 620) * 28 / 830
        saddle = _box(58, 60, top_z - 24 - beam_top, (x, 0, (top_z - 24 + beam_top) / 2))
        yield part(f"rail_load_saddle_{i}", saddle, "#607F91")
        yield part(f"rail_damped_support_{i}", _box(58, 2 * half_width, 12, (x, 0, top_z - 18)), "#242B2E")
        # Full-height local web doubler closes the load path around web windows.
        yield part(f"rail_web_doubler_{i}", _box(58, 20, 2 * beam_top, (x, 0, 0)), "#B97B1D")
    # Profiled brackets fit each ramp underside and the sloping upper chord.
    # At each outer quarter point they carry ramp loads directly into the beam.
    for i, (x, outer, inner) in enumerate(((outer_entry + 30, outer_entry, inner_entry),
                                            (outer_exit - 30, outer_exit, inner_exit)), 1):
        def underside(at_x):
            return top_z - 12 + 10 * (at_x - inner) / (outer - inner)

        x0, x1 = x - 20, x + 20
        beam0 = 78 - (x0 - 620) * 28 / 830
        beam1 = 78 - (x1 - 620) * 28 / 830
        bracket = _xz_plate([(x0, beam0), (x1, beam1),
                             (x1, underside(x1)), (x0, underside(x0))], 2 * half_width)
        yield part(f"ramp_support_{i}", bracket, "#607F91")

    end = _box(10, 64, 96, (1445, 0, 0))
    yield part("distal_end_plate", end, "#38454C")

    # Long side-contact cassette is centred at the hinge elevation, below
    # the rail. Its cylinder axis follows the arm, giving the same convex
    # working face over the full longitudinal landing range. At Z=0 the
    # face lies at world Y=+125; away from Z=0 it recedes from the vehicle.
    shell_x = BOOSTER_X - HINGE_X
    pad_back_radius = BUFFER_RADIUS - BUFFER_THICKNESS
    backing_radius = pad_back_radius - BUFFER_BACKING_THICKNESS
    yield part("shell_buffer", _buffer_strip(BUFFER_RADIUS, pad_back_radius), "#303B3E")
    backing = _buffer_strip(pad_back_radius, backing_radius)
    yield part("shell_buffer_backing", backing, "#91A9B6")
    # Three support stations span the long cassette. Each bracket follows
    # the backing's outer cylinder, then reaches the web's Y=-6 face. Upper
    # and lower ears attach outside the web windows; no steel enters the pad.
    center_y = SHELL_RADIUS - HINGE_OFFSET_Y + BUFFER_RADIUS
    z0, z1 = BUFFER_HEIGHT / 2 - 12, BUFFER_HEIGHT / 2

    def backing_y(z):
        return center_y - math.sqrt(backing_radius ** 2 - z ** 2)

    for i, dx in enumerate((-180, 0, 180), 1):
        x = shell_x + dx
        upper_ear = (cq.Workplane("YZ").moveTo(backing_y(z0), z0)
                     .threePointArc((backing_y((z0 + z1) / 2), (z0 + z1) / 2),
                                    (backing_y(z1), z1))
                     .lineTo(-6, z1).lineTo(-6, z0).close().extrude(12)
                     .translate((x - 6, 0, 0)))
        bore = (cq.Workplane("XY").workplane(offset=z0 - 1)
                .center(x, -22).circle(3.2).extrude(14))
        upper_ear = upper_ear.cut(bore)
        head = (cq.Workplane("XY").workplane(offset=z1)
                .center(x, -22).polygon(6, 11).extrude(4))
        shank = (cq.Workplane("XY").workplane(offset=z0)
                 .center(x, -22).circle(3).extrude(12))
        upper_clamp = head.union(shank)
        for j, lower in enumerate((False, True), 1):
            ear = upper_ear.mirror("XY") if lower else upper_ear
            clamp = upper_clamp.mirror("XY") if lower else upper_clamp
            yield part(f"shell_buffer_mount_{i}_{j}", ear, "#607F91")
            yield part(f"shell_buffer_clamp_{i}_{j}", clamp, "#B8C1C4")
