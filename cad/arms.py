"""Editable catch-arm fabrication parts; dimensions are millimetres.

Hinge origin is (0, 0, 0); the beam points along +X.
The upward bearing rail receives a booster lug from above.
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


# Two unified circular tube diameters (mm) for the 3-chord space-truss catch arm:
# - D_MAIN (Ø24 mm): 3 main longitudinal chords + primary root diagonal strut
# - D_BRACE (Ø16 mm): all horizontal, vertical, and inclined Warren web rods & sub-braces
# Cross-section aspect ratio: upper-chord spacing W=72 mm < vertical chord spacing H=118 mm (W/H=0.61)
R_MAIN = 12.0
R_BRACE = 8.0
TRUSS_Y_IN = -12.0
TRUSS_Y_OUT = 60.0   # 72 mm chord centre-to-centre width (< 118 mm vertical chord height)
TRUSS_Z_TOP = 60.0
TRUSS_Z_BOT = -58.0  # 118 mm chord centre-to-centre height (W/H = 0.610)


def _box(x, y, z, center):
    return cq.Workplane("XY").box(x, y, z).translate(center)


def _rod(p0, p1, radius):
    v0 = cq.Vector(*p0)
    v1 = cq.Vector(*p1)
    dv = v1 - v0
    return cq.Solid.makeCylinder(radius, dv.Length, v0, dv)


def _sphere(p, radius):
    return cq.Solid.makeSphere(radius, cq.Vector(*p))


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

    # 3-chord circular-tube space truss (unified Ø24 mm main chords & Ø16 mm web rods):
    # - Twin upper chords at Z=+60 (inner Y=-12, outer Y=+60; W=72 mm c-to-c < H=118 mm height)
    # - Single lower chord at (Y=-12, Z=-58) directly beneath the inner upper chord
    # - 11 bays (120 mm pitch, X=120..1440) of Ø16 mm Warren bracing on all 3 truss planes,
    #   placing station k=8 directly on the X=1080 mm nominal catch plane
    # - Dedicated Root Transition Box-Yoke & Cylindrical Sockets (X=0..120 mm) connecting the
    #   circular-rod truss to the slewing drive and upper/lower carriage frame bearings
    stations = [120.0 + 120.0 * k for k in range(12)]  # 120 .. 1440 mm (k=8 is 1080 mm)
    shell_x = BOOSTER_X - HINGE_X

    # 1. Twin Ø24 mm straight upper chords + Ø16 mm top-plane transverse ties & Warren diagonals
    u_chords = [
        _rod((96.0, TRUSS_Y_IN, TRUSS_Z_TOP), (1446.0, TRUSS_Y_IN, TRUSS_Z_TOP), R_MAIN),
        _rod((96.0, TRUSS_Y_OUT, TRUSS_Z_TOP), (1446.0, TRUSS_Y_OUT, TRUSS_Z_TOP), R_MAIN),
        _rod((102.0, TRUSS_Y_IN, TRUSS_Z_TOP), (102.0, TRUSS_Y_OUT, TRUSS_Z_TOP), R_BRACE),
    ]
    u_ties = [_rod((xk, TRUSS_Y_IN, TRUSS_Z_TOP), (xk, TRUSS_Y_OUT, TRUSS_Z_TOP), R_BRACE) for xk in stations]
    u_diags = [
        _rod((stations[k], TRUSS_Y_IN, TRUSS_Z_TOP), (stations[k + 1], TRUSS_Y_OUT, TRUSS_Z_TOP), R_BRACE)
        if k % 2 == 0 else
        _rod((stations[k], TRUSS_Y_OUT, TRUSS_Z_TOP), (stations[k + 1], TRUSS_Y_IN, TRUSS_Z_TOP), R_BRACE)
        for k in range(len(stations) - 1)
    ]
    upper_chord_solid = u_chords[0].fuse(*u_chords[1:]).fuse(*u_ties).fuse(*u_diags)

    # 2. Main Ø24 mm lower chord + bottom planar socket/weld bosses at Z=-70 mm
    lower_members = [
        _rod((84.0, TRUSS_Y_IN, TRUSS_Z_BOT), (1446.0, TRUSS_Y_IN, TRUSS_Z_BOT), R_MAIN),
        _box(58, 16, 12, (113.0, TRUSS_Y_IN, -64.0)).val(),
        _box(32, 16, 12, (240.0, TRUSS_Y_IN, -64.0)).val(),
        _box(56, 16, 12, (480.0, TRUSS_Y_IN, -64.0)).val(),
    ]
    lower_chord_solid = lower_members[0].fuse(*lower_members[1:])

    # 3. Spatial Ø16 mm circular-rod web (inner vertical plane + outer inclined plane)
    w_nodes, w_posts, w_diags = [], [], []
    for xk in stations:
        w_nodes.append(_sphere((xk, TRUSS_Y_IN, TRUSS_Z_BOT), R_BRACE + 1.5))
        w_nodes.append(_sphere((xk, TRUSS_Y_IN, TRUSS_Z_TOP), R_BRACE + 1.5))
        w_nodes.append(_sphere((xk, TRUSS_Y_OUT, TRUSS_Z_TOP), R_BRACE + 1.5))
        w_posts.append(_rod((xk, TRUSS_Y_IN, TRUSS_Z_BOT), (xk, TRUSS_Y_IN, TRUSS_Z_TOP), R_BRACE))
        w_posts.append(_rod((xk, TRUSS_Y_IN, TRUSS_Z_BOT), (xk, TRUSS_Y_OUT, TRUSS_Z_TOP), R_BRACE))
    for k in range(len(stations) - 1):
        x0, x1 = stations[k], stations[k + 1]
        if k % 2 == 0:
            w_diags.append(_rod((x0, TRUSS_Y_IN, TRUSS_Z_TOP), (x1, TRUSS_Y_IN, TRUSS_Z_BOT), R_BRACE))
            w_diags.append(_rod((x0, TRUSS_Y_OUT, TRUSS_Z_TOP), (x1, TRUSS_Y_IN, TRUSS_Z_BOT), R_BRACE))
        else:
            w_diags.append(_rod((x0, TRUSS_Y_IN, TRUSS_Z_BOT), (x1, TRUSS_Y_IN, TRUSS_Z_TOP), R_BRACE))
            w_diags.append(_rod((x0, TRUSS_Y_IN, TRUSS_Z_BOT), (x1, TRUSS_Y_OUT, TRUSS_Z_TOP), R_BRACE))
    # Three Ø16 mm vertical mounting stations for the 500 mm side buffer cassette
    for dx in (-180, 0, 180):
        bx = shell_x + dx
        if dx != 0:
            w_posts.append(_rod((bx, TRUSS_Y_IN, TRUSS_Z_BOT), (bx, TRUSS_Y_IN, TRUSS_Z_TOP), R_BRACE))
        w_nodes.append(_box(12, 10, 65, (bx, -16.0, 0.0)).val())
    # Root gusset boss on the +Y side of lower_chord provides a flat Z=-70 mm face for heel/web
    root_heel_fin = (
        _box(28, 10, 34, (128.0, 5.5, -53.0)).val()
        .fuse(_box(28, 22, 10, (126.0, -4.5, -40.0)).val())
        .cut(lower_chord_solid)
    )
    w_nodes.append(root_heel_fin)
    web = w_nodes[0].fuse(*w_nodes[1:]).fuse(*w_posts).fuse(*w_diags)
    yield part("perforated_structural_web", cq.Workplane("XY").newObject([web]), "#D99827")
    yield part("upper_chord", cq.Workplane("XY").newObject([upper_chord_solid]), "#E4A735")
    yield part("lower_chord", cq.Workplane("XY").newObject([lower_chord_solid]), "#B97B1D")

    # 4. Dedicated Lower Frame-Bearing & Root Transition Bracket (Z=-199..-70):
    # Connects the coaxial lower carriage bearing housing directly to the root transition
    # yoke and provides the lower socket clevis for the Ø24 mm diagonal brace.
    lower_collar = (cq.Workplane("XY").workplane(offset=-199)
                    .circle(64).circle(46).extrude(18).val())
    heel_base = _box(88, 20, 18, (98.0, TRUSS_Y_IN, -190.0)).val()
    heel_col_outer = _box(22, 20, 129, (131.0, TRUSS_Y_IN, -134.5)).val()
    heel_col_inner = _box(18, 18, 129, (89.0, TRUSS_Y_IN, -134.5)).val()
    heel_mid_rib = _box(52, 16, 14, (110.0, TRUSS_Y_IN, -134.0)).val()
    heel_top_cap = (
        _box(58, 16, 8, (113.0, TRUSS_Y_IN, -74.0)).val()
        .fuse(_box(28, 16, 8, (128.0, 2.5, -74.0)).val())
    )
    heel_end_lug = _box(18, 16, 24, (133.0, TRUSS_Y_IN, -187.0)).val()
    heel_clip = _box(160, 160, 129, (62.0, 0.0, -134.5)).val()  # X<=-18..142, Z=-199..-70
    bore_cutter = cq.Solid.makeCylinder(46, 60, cq.Vector(0, 0, -210))
    coax_step_cutter = (cq.Workplane("XY").workplane(offset=-181)
                        .circle(68.2).extrude(30).val())
    heel_solid = (
        lower_collar.fuse(heel_base, heel_col_outer, heel_col_inner, heel_mid_rib, heel_top_cap, heel_end_lug)
        .clean()
        .intersect(heel_clip)
        .cut(bore_cutter)
        .cut(coax_step_cutter)
    )
    yield part("root_deep_heel", cq.Workplane("XY").newObject([heel_solid]), "#B97B1D")

    # 5. Triangulated lower root diagonal brace: Ø24 mm main inclined rod + Ø16 mm sub-rod
    # with Ø30 mm cylindrical end sockets landing beneath truss stations k=1 (X=240) and k=3 (X=480)
    brace_lug = _box(12, 16, 24, (148.0, TRUSS_Y_IN, -187.0)).val()
    brace_sock_bot = _rod((145.0, TRUSS_Y_IN, -187.0), (175.0, TRUSS_Y_IN, -176.5), R_MAIN + 3.0)
    brace_sock_top = _rod((445.0, TRUSS_Y_IN, -82.2), (480.0, TRUSS_Y_IN, -70.0), R_MAIN + 3.0)
    brace_main_rod = _rod((145.0, TRUSS_Y_IN, -187.0), (480.0, TRUSS_Y_IN, -70.0), R_MAIN)
    brace_sub_rod = _rod((300.0, TRUSS_Y_IN, -132.8), (240.0, TRUSS_Y_IN, -70.0), R_BRACE)
    brace_top_outer = _box(56, 16, 8, (480.0, TRUSS_Y_IN, -74.0)).val()
    brace_top_inner = _box(32, 16, 8, (240.0, TRUSS_Y_IN, -74.0)).val()
    brace_clip = _box(420, 80, 129, (352.0, TRUSS_Y_IN, -134.5)).val()  # X=142..562, Z=-199..-70
    brace_solid = (
        brace_lug.fuse(
            brace_sock_bot,
            brace_sock_top,
            brace_main_rod,
            brace_sub_rod,
            brace_top_outer,
            brace_top_inner,
        )
        .clean()
        .intersect(brace_clip)
    )
    yield part("root_diagonal_brace", cq.Workplane("XY").newObject([brace_solid]), "#D99827")

    # 6. Dedicated Root Transition Yoke & Coaxial Hub (X=-79..+114 mm, Z=-68..+78 mm):
    # Bridges the slewing drive (Z=-50) and upper carriage frame bearing (Z=+94) to
    # three Ø32 mm cylindrical tube sockets that receive the Ø24 mm truss chords.
    hub_barrel = cq.Workplane("XY").workplane(offset=-48).circle(79).circle(32).extrude(126).val()
    yoke_top_plate = _box(58, 96, 24, (79.0, 24.0, 60.0)).val()
    yoke_bot_plate = _box(52, 44, 22, (82.0, 0.0, -37.0)).val()
    yoke_bulkhead = (
        cq.Workplane("YZ")
        .polyline([(-24, -48), (12, -48), (72, 48), (72, 72), (-24, 72)])
        .close().extrude(26).translate((82.0, 0, 0)).val()
    )
    sock_u_in = _rod((88.0, TRUSS_Y_IN, TRUSS_Z_TOP), (114.0, TRUSS_Y_IN, TRUSS_Z_TOP), R_MAIN + 4.0)
    sock_u_out = _rod((88.0, TRUSS_Y_OUT, TRUSS_Z_TOP), (114.0, TRUSS_Y_OUT, TRUSS_Z_TOP), R_MAIN + 4.0)
    sock_l_in = (
        _rod((88.0, TRUSS_Y_IN, TRUSS_Z_BOT), (114.0, TRUSS_Y_IN, TRUSS_Z_BOT), R_MAIN + 3.5)
        .fuse(_box(26, 24, 18, (101.0, TRUSS_Y_IN, -50.0)).val())
        .intersect(_box(80, 80, 150, (100.0, TRUSS_Y_IN, 6.0)).val())  # keep Z >= -69.0 mm
    )
    hub_bore = cq.Solid.makeCylinder(32, 200, cq.Vector(0, 0, -80))
    hub_solid = (
        hub_barrel.fuse(yoke_top_plate, yoke_bot_plate, yoke_bulkhead, sock_u_in, sock_u_out, sock_l_in)
        .cut(hub_bore)
        .cut(upper_chord_solid)
        .cut(lower_chord_solid)
        .cut(web)
    )
    yield part("hinge_hub", cq.Workplane("XY").newObject([hub_solid]), "#38454C")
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
    # The saddles cradle the inner Ø24 mm upper chord and brace across to the
    # outer Ø24 mm chord at Y=+96 via Ø16 mm outrigger struts.
    for i, x in enumerate((inner_entry + 20, inner_exit - 20), 1):
        cradle = _box(
            58, 2 * half_width, top_z - 24 - TRUSS_Z_TOP, (x, 0, (top_z - 24 + TRUSS_Z_TOP) / 2)
        ).val()
        outrigger = _rod((x, 12.0, 66.0), (x, TRUSS_Y_OUT, TRUSS_Z_TOP), R_BRACE)
        saddle_solid = cradle.fuse(outrigger).clean().cut(upper_chord_solid).cut(web)
        yield part(f"rail_load_saddle_{i}", cq.Workplane("XY").newObject([saddle_solid]), "#607F91")
        yield part(f"rail_damped_support_{i}", _box(58, 2 * half_width, 12, (x, 0, top_z - 18)), "#242B2E")
        # Outer chord tubular clamp sleeves reinforce the outer chord at each outrigger station.
        sleeve = _rod(
            (x - 22, TRUSS_Y_OUT, TRUSS_Z_TOP), (x + 22, TRUSS_Y_OUT, TRUSS_Z_TOP), R_MAIN + 2.5
        ).cut(upper_chord_solid)
        yield part(f"rail_web_doubler_{i}", cq.Workplane("XY").newObject([sleeve]), "#B97B1D")
    # Profiled brackets fit each ramp underside and cradle the inner Ø24 mm upper chord.
    for i, (x, outer, inner) in enumerate(((outer_entry + 30, outer_entry, inner_entry),
                                            (outer_exit - 30, outer_exit, inner_exit)), 1):
        def underside(at_x):
            return top_z - 12 + 10 * (at_x - inner) / (outer - inner)

        x0, x1 = x - 20, x + 20
        bracket_raw = _xz_plate([(x0, TRUSS_Z_TOP), (x1, TRUSS_Z_TOP),
                                 (x1, underside(x1)), (x0, underside(x0))], 2 * half_width).val()
        bracket_solid = bracket_raw.cut(upper_chord_solid).cut(web)
        yield part(f"ramp_support_{i}", cq.Workplane("XY").newObject([bracket_solid]), "#607F91")

    # Tubular triangular end-frame capping the 3 main Ø24 mm chords at X=1440..1452 mm
    end_nodes = [(1445.0, TRUSS_Y_IN, TRUSS_Z_TOP),
                 (1445.0, TRUSS_Y_OUT, TRUSS_Z_TOP),
                 (1445.0, TRUSS_Y_IN, TRUSS_Z_BOT)]
    end_parts = [_rod((1440.0, y, z), (1450.0, y, z), R_MAIN + 1.5) for _, y, z in end_nodes]
    for a, b in ((end_nodes[0], end_nodes[1]), (end_nodes[1], end_nodes[2]), (end_nodes[2], end_nodes[0])):
        end_parts.append(_rod(a, b, R_BRACE))
    end_solid = end_parts[0].fuse(*end_parts[1:]).clean()
    yield part("distal_end_plate", cq.Workplane("XY").newObject([end_solid]), "#38454C")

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
