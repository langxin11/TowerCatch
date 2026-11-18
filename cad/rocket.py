"""Four-fin first-stage booster concept. Dimensions are in local millimetres."""
from __future__ import annotations

import math

import cadquery as cq

from catch_geometry import BOOSTER_HEIGHT, FIN_AXIS_Z, CATCH_RING_CENTER_Z, SHELL_RADIUS
from catch_geometry import (CATCH_FOOT_RADIUS, CATCH_FOOT_BOTTOM_Z, CATCH_FOOT_HEIGHT,
                            CATCH_FOOT_OFFSET_Y, CATCH_BRACKET_WIDTH, CATCH_BRACKET_HEIGHT)


SATIN = "#DDDCD4"
STAINLESS = "#ACB8B9"
DARK_STEEL = "#586772"
GRAPHITE = "#323D42"
OCHRE = "#C29142"


def ring(radius, bore, bottom, height):
    return (cq.Workplane("XY").workplane(offset=bottom)
            .circle(radius).circle(bore).extrude(height).val())


def cylinder(radius, length, origin, direction=(0, 0, 1)):
    return cq.Solid.makeCylinder(radius, length, cq.Vector(*origin), cq.Vector(*direction))


def indexed(shape, angle):
    return shape.rotate((0, 0, 0), (0, 0, 1), angle)


def rocket_envelope():
    """Bare cylindrical reference, excluding fittings and grid fins."""
    return cylinder(SHELL_RADIUS, BOOSTER_HEIGHT, (0, 0, -BOOSTER_HEIGHT / 2))


def grid_fin():
    # Horizontal lattice with open cells along the flow. The slight incidence
    # makes the cell depth visible in both side and overhead views.
    outline = [(148, -39), (163, -51), (251, -51), (273, -35),
               (273, 35), (251, 51), (163, 51), (148, 39)]
    panel = cq.Workplane("XY").polyline(outline).close().extrude(23)
    centres = [(167 + i * 21, -31.5 + j * 21) for i in range(5) for j in range(4)]
    cells = cq.Workplane("XY").workplane(offset=-1).pushPoints(centres).rect(16, 16).extrude(25)
    return (panel.cut(cells).val().translate((0, 0, -11.5))
            .rotate((0, 0, 0), (1, 0, 0), 10).translate((0, 0, FIN_AXIS_Z)))


def rocket_parts():
    r = SHELL_RADIUS
    z = CATCH_RING_CENTER_Z
    # The tank is a shell; the loaded section has a thicker annular frame.
    courses = [
        ("aft_skirt", -953, -852, DARK_STEEL),
        ("aft_trim", -852, -842, OCHRE),
        ("aft_shell", -842, -462, SATIN),
        ("aft_seam", -462, -459, STAINLESS),
        ("tank", -459, 150, SATIN),
        ("forward_seam", 150, 153, STAINLESS),
        ("upper_tank", 153, z-34, SATIN),
        ("fin_bay", z+34, 902, SATIN),
        ("separation_band", 902, 912, DARK_STEEL),
    ]
    for name, low, high, colour in courses:
        yield "booster_" + name, ring(r, r-4, low, high-low), colour

    # Continuous reinforcing ring; radial brackets meet its cylindrical face.
    frame = ring(r, r-22, z-34, 68)
    yield "booster_catch_ring_frame", frame, STAINLESS
    bracket_bottom = CATCH_FOOT_BOTTOM_Z + CATCH_FOOT_HEIGHT
    for side, sign in (("left", 1), ("right", -1)):
        # Remove the ring envelope to create a matching curved root without
        # overlapping the reinforcing frame. The foot meets the flat underside.
        blank = (cq.Workplane("XY").box(CATCH_BRACKET_WIDTH, CATCH_FOOT_OFFSET_Y+CATCH_FOOT_RADIUS,
                                       CATCH_BRACKET_HEIGHT)
                 .translate((0, sign*(CATCH_FOOT_OFFSET_Y+CATCH_FOOT_RADIUS)/2,
                             bracket_bottom+CATCH_BRACKET_HEIGHT/2)).val())
        envelope = cylinder(r, CATCH_BRACKET_HEIGHT, (0, 0, bracket_bottom))
        bracket = blank.cut(envelope)
        foot = cylinder(CATCH_FOOT_RADIUS, CATCH_FOOT_HEIGHT,
                        (0, sign*CATCH_FOOT_OFFSET_Y, CATCH_FOOT_BOTTOM_Z))
        yield f"booster_{side}_catch_bracket", bracket, DARK_STEEL
        yield f"booster_{side}_catch_foot", foot, "#CED6D6"

    panel = grid_fin()
    bearing = cylinder(20, 19, (r-3, 0, FIN_AXIS_Z), (1, 0, 0))
    shaft = cylinder(12, 18, (r+16, 0, FIN_AXIS_Z), (1, 0, 0))
    for i, angle in enumerate((45, 135, 225, 315), start=1):
        yield f"booster_fin_{i}_bearing", indexed(bearing, angle), DARK_STEEL
        yield f"booster_fin_{i}_shaft", indexed(shaft, angle), STAINLESS
        yield f"booster_grid_fin_{i}", indexed(panel, angle), "#77878B"

    # Vented stage-separation ring, open at the top. Windows are cut through
    # the full wall, and a low dome closes the tank below the vent openings.
    crown = ring(r, r-5, 912, 80)
    port = (cq.Workplane("YZ").center(0, 953).rect(39, 49).extrude(20)
            .edges("|X").fillet(5).val().translate((r-13, 0, 0)))
    crown = crown.cut(*(indexed(port, 30*i) for i in range(12)))
    yield "booster_vented_interstage", crown, STAINLESS
    yield "booster_separation_flange", ring(r, r-11, 992, 8), SATIN
    dome = (cq.Workplane("XZ").moveTo(0, 894).lineTo(120, 894).lineTo(120, 900)
            .bezier([(89, 917), (43, 927), (0, 927)], includeCurrent=True)
            .close().revolve(360, (0, 0), (0, 1)))
    yield "booster_forward_bulkhead", dome, GRAPHITE

    deck = cylinder(r-3, 10, (0, 0, -943))
    yield "booster_engine_mount", deck, GRAPHITE
    # Three distinct central landing bells, with two rings of shorter bells.
    # Profiles and spacing are visual approximations for the scale assembly.
    def bell(height):
        return (cq.Workplane("XZ").moveTo(4, 0).lineTo(7, 0).lineTo(7, -8)
                .threePointArc((9, -height*0.62), (14, -height))
                .lineTo(11.7, -height).threePointArc((6.5, -height*0.60), (4, -8))
                .close().revolve(360, (0, 0), (0, 1)).val())
    rings = ((3, 19, 57, "central"), (10, 55, 48, "middle"), (20, 97, 45, "outer"))
    for count, radial, length, name in rings:
        nozzle = bell(length)
        bells = [
            nozzle.translate(
                (radial * math.cos(i * math.tau / count), radial * math.sin(i * math.tau / count), -943)
            )
            for i in range(count)
        ]
        if name == "central":
            for i, shape in enumerate(bells, start=1):
                yield f"booster_landing_bell_{i}", shape, STAINLESS
        else:
            yield f"booster_{name}_engine_bells", cq.Compound.makeCompound(bells), DARK_STEEL
