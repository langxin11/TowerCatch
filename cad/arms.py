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
    supports and transverse saddles directly into the 3-chord space truss.
    """
    if side not in ("left", "right"):
        raise ValueError("side must be 'left' or 'right'")

    def part(name, shape, color):
        if side == "right":
            shape = shape.mirror("XZ")
        return f"{side}_{name}", shape, color

    # 3-chord triangular space truss inspired by the Fusion 360 reference:
    # - Two upper chords (inner Y=-13, outer Y=+37) + top plan Warren bracing
    # - One lower chord (Y=-13) directly beneath the inner upper chord
    # - Inner vertical Warren web + outer inclined Warren web (10 bays, 132 mm pitch)
    # - Coaxial lower root bearing collar (Z=-199..-181) engaging the carriage frame
    hub_cutter = cq.Solid.makeCylinder(79, 240, cq.Vector(0, 0, -100))
    stations = [110 + 132 * k for k in range(11)]  # 110 .. 1430 mm

    # 1. Spatial truss web (inner vertical plane + outer inclined plane + root gussets)
    inner_web = _box(1440 - 62, 14, 104, ((62 + 1440) / 2, -14, 2))
    outer_profile = [(-17, -50), (-5, -50), (41, 54), (29, 54)]
    outer_web = (cq.Workplane("YZ").polyline(outer_profile).close()
                 .extrude(1440 - 72).translate((72, 0, 0)))
    root_diaphragm = (cq.Workplane("YZ").polyline([(-21, -50), (-5, -50), (41, 54), (-21, 54)])
                      .close().extrude(118 - 62).translate((62, 0, 0)))

    window_cuts = []
    for k in range(10):
        xa, xb = stations[k] + 8, stations[k + 1] - 8
        z_bot, z_top = -44, 48
        if k % 2 == 0:
            tris = [[(xa, z_bot), (xb - 18, z_bot), (xa, z_top - 14)],
                    [(xa + 18, z_top), (xb, z_top), (xb, z_bot + 14)]]
        else:
            tris = [[(xa, z_bot + 14), (xa, z_top), (xb - 18, z_top)],
                    [(xa + 18, z_bot), (xb, z_bot), (xb, z_top - 14)]]
        for tri in tris:
            window_cuts.append(
                cq.Workplane("XZ").polyline(tri).close().extrude(60, both=True).val()
            )
    windows_compound = cq.Compound.makeCompound(window_cuts)
    inner_truss = inner_web.val().cut(windows_compound)
    outer_truss = outer_web.val().cut(windows_compound)

    # Solid vertical mounting posts on the inner face at the 3 side-buffer stations
    shell_x = BOOSTER_X - HINGE_X
    buffer_posts = [_box(14, 14, 104, (shell_x + dx, -14, 2)).val() for dx in (-180, 0, 180)]
    # Side root gusset fin extends to Z=-68 beside lower_chord to share a flat face with heel
    root_heel_fin = _box(40, 12, 24, (125, 1, -56)).val()

    web = (inner_truss.fuse(outer_truss, root_diaphragm.val(), root_heel_fin, *buffer_posts)
           .clean().cut(hub_cutter))
    yield part("perforated_structural_web", cq.Workplane("XY").newObject([web]), "#D99827")

    # 2. Twin upper chords + root yoke + top horizontal cross-ties & Warren plan bracing
    inner_top = _box(1440 - 62, 16, 18, ((62 + 1440) / 2, -13, 63)).val()
    outer_top = _box(1440 - 62, 16, 18, ((62 + 1440) / 2, 37, 63)).val()
    root_top_yoke = _box(118 - 62, 66, 18, ((62 + 118) / 2, 12, 63)).val()
    top_members = [inner_top, outer_top, root_top_yoke]
    for xk in stations:
        top_members.append(_box(16, 36, 14, (xk, 12, 63)).val())
    for k in range(10):
        x0, x1 = stations[k], stations[k + 1]
        pts = ([(x0 + 4, -5), (x0 + 18, -5), (x1 - 4, 29), (x1 - 18, 29)]
               if k % 2 == 0 else
               [(x0 + 4, 29), (x0 + 18, 29), (x1 - 4, -5), (x1 - 18, -5)])
        diag = (cq.Workplane("XY").workplane(offset=57)
                .polyline(pts).close().extrude(12).val())
        top_members.append(diag)
    upper_chord_solid = top_members[0].fuse(*top_members[1:]).clean().cut(hub_cutter)
    yield part("upper_chord", cq.Workplane("XY").newObject([upper_chord_solid]), "#E4A735")

    # 3. Lower main chord + root flare
    lower_main = _box(1440 - 62, 16, 18, ((62 + 1440) / 2, -13, -59)).val()
    lower_flare = _box(104 - 62, 44, 18, ((62 + 104) / 2, 1, -59)).val()
    lower_chord_solid = lower_main.fuse(lower_flare).clean().cut(hub_cutter)
    yield part("lower_chord", cq.Workplane("XY").newObject([lower_chord_solid]), "#B97B1D")

    # 4. Extended rotating root with coaxial lower bearing collar (Z=-199..-181):
    # Transfers cantilever compression and vertical load directly into the
    # carriage lower frame bearing journal, relieving the slewing motor.
    lower_collar = (cq.Workplane("XY").workplane(offset=-199)
                    .circle(64).circle(46).extrude(18).val())
    heel_arm = _box(145 - 52, 18, 18, ((52 + 145) / 2, -11, -190)).val()
    heel_post = _box(40, 28, 113, (125, -7, -124.5)).val()
    heel_window = _box(18, 34, 74, (125, -7, -124.5)).val()
    bore_cutter = cq.Solid.makeCylinder(46, 60, cq.Vector(0, 0, -210))
    heel_solid = (lower_collar.fuse(heel_arm, heel_post).clean()
                  .cut(heel_window).cut(bore_cutter))
    yield part("root_deep_heel", cq.Workplane("XY").newObject([heel_solid]), "#B97B1D")

    # Triangulated lower root diagonal brace + intermediate sub-truss post
    brace_main = (cq.Workplane("XZ", origin=(0, -13, 0))
                  .polyline([(145, -199), (145, -181), (486, -68), (536, -68)])
                  .close().extrude(7, both=True).val())
    brace_sub = (cq.Workplane("XZ", origin=(0, -13, 0))
                 .polyline([(280, -148), (312, -138), (268, -68), (236, -68)])
                 .close().extrude(7, both=True).val())
    brace_solid = brace_main.fuse(brace_sub).clean()
    yield part("root_diagonal_brace", cq.Workplane("XY").newObject([brace_solid]), "#D99827")

    # 5. Annular rotating main hub: mates with the drive interface at Z=-50
    # and the carriage upper frame bearing housing above Z=+93.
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
    # The saddles bridge both upper chords at Z=+72; elastomer layers are captured
    # under the rail rather than presented as obsolete lateral squeeze pads.
    beam_top = 72.0
    for i, x in enumerate((inner_entry + 20, inner_exit - 20), 1):
        saddle = _box(58, 66, top_z - 24 - beam_top, (x, 12, (top_z - 24 + beam_top) / 2))
        yield part(f"rail_load_saddle_{i}", saddle, "#607F91")
        yield part(f"rail_damped_support_{i}", _box(58, 2 * half_width, 12, (x, 0, top_z - 18)), "#242B2E")
        # Outer chord cheek doublers reinforce the upper chord under the rail saddles.
        yield part(f"rail_web_doubler_{i}", _box(58, 8, 18, (x, 49, 63)), "#B97B1D")
    # Profiled brackets fit each ramp underside and the horizontal upper deck (Z=+72).
    for i, (x, outer, inner) in enumerate(((outer_entry + 30, outer_entry, inner_entry),
                                            (outer_exit - 30, outer_exit, inner_exit)), 1):
        def underside(at_x):
            return top_z - 12 + 10 * (at_x - inner) / (outer - inner)

        x0, x1 = x - 20, x + 20
        bracket = _xz_plate([(x0, beam_top), (x1, beam_top),
                             (x1, underside(x1)), (x0, underside(x0))], 2 * half_width)
        yield part(f"ramp_support_{i}", bracket, "#607F91")

    end = (cq.Workplane("YZ")
           .polyline([(-22, -68), (-4, -68), (46, 54), (46, 72), (-22, 72)])
           .close().extrude(10).translate((1440, 0, 0)))
    yield part("distal_end_plate", end, "#38454C")

    # Long side-contact cassette is centred at the hinge elevation, below
    # the rail. Its cylinder axis follows the arm, giving the same convex
    # working face over the full longitudinal landing range. At Z=0 the
    # face lies at world Y=+125; away from Z=0 it recedes from the vehicle.
    pad_back_radius = BUFFER_RADIUS - BUFFER_THICKNESS
    backing_radius = pad_back_radius - BUFFER_BACKING_THICKNESS
    yield part("shell_buffer", _buffer_strip(BUFFER_RADIUS, pad_back_radius), "#303B3E")
    backing = _buffer_strip(pad_back_radius, backing_radius)
    yield part("shell_buffer_backing", backing, "#91A9B6")
    # Three support stations span the long cassette. Each bracket follows
    # the backing's outer cylinder, then reaches the inner truss face at Y=-21.
    center_y = SHELL_RADIUS - HINGE_OFFSET_Y + BUFFER_RADIUS
    z0, z1 = BUFFER_HEIGHT / 2 - 12, BUFFER_HEIGHT / 2

    def backing_y(z):
        return center_y - math.sqrt(backing_radius ** 2 - z ** 2)

    for i, dx in enumerate((-180, 0, 180), 1):
        x = shell_x + dx
        upper_ear = (cq.Workplane("YZ").moveTo(backing_y(z0), z0)
                     .threePointArc((backing_y((z0 + z1) / 2), (z0 + z1) / 2),
                                    (backing_y(z1), z1))
                     .lineTo(-21, z1).lineTo(-21, z0).close().extrude(12)
                     .translate((x - 6, 0, 0)))
        bore = (cq.Workplane("XY").workplane(offset=z0 - 1)
                .center(x, -28).circle(3.2).extrude(14))
        upper_ear = upper_ear.cut(bore)
        head = (cq.Workplane("XY").workplane(offset=z1)
                .center(x, -28).polygon(6, 10).extrude(4))
        shank = (cq.Workplane("XY").workplane(offset=z0)
                 .center(x, -28).circle(3).extrude(12))
        upper_clamp = head.union(shank)
        for j, lower in enumerate((False, True), 1):
            ear = upper_ear.mirror("XY") if lower else upper_ear
            clamp = upper_clamp.mirror("XY") if lower else upper_clamp
            yield part(f"shell_buffer_mount_{i}_{j}", ear, "#607F91")
            yield part(f"shell_buffer_clamp_{i}_{j}", clamp, "#B8C1C4")
