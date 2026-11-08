"""Sliding wrap carriage and fixed guide hardware, in world millimetres.

This is a kinematic/appearance concept, not a rated lifting mechanism. Four
dedicated rails guide the welded wrap frame; two retractable pins engage
perforated racks. All drive components move with the frame. The raised upper
crossbeam clears the complete arm opening sweep.
"""
from __future__ import annotations

import math
import cadquery as cq

try:
    from .catch_geometry import (HINGE_Z, HINGE_X, HINGE_OFFSET_Y, TOWER_HEIGHT,
                                 TOWER_BAY_COUNT, TOWER_CENTRE_X)
    from .tower import _box, _compound, _bolt, _tube, FRAME, EDGE, STEEL, DARK, CHARCOAL, ACCENT
except ImportError:
    from catch_geometry import (HINGE_Z, HINGE_X, HINGE_OFFSET_Y, TOWER_HEIGHT,
                                TOWER_BAY_COUNT, TOWER_CENTRE_X)
    from tower import _box, _compound, _bolt, _tube, FRAME, EDGE, STEEL, DARK, CHARCOAL, ACCENT

GUIDE_X = (-455.0, 75.0)
GUIDE_Y = 315.0
GUIDE_BOTTOM = 120.0
GUIDE_TOP = TOWER_HEIGHT - 80.0
LOWER_FRAME_Z = HINGE_Z - 254.0
UPPER_FRAME_Z = HINGE_Z + 180.0
LOCK_PITCH = 100.0
LOCK_HOLE_RADIUS = 12.0
LOCK_PIN_RADIUS = 10.0
LOCK_RETRACT_STROKE = 100.0
LOCK_FIRST_Z = GUIDE_BOTTOM + ((LOWER_FRAME_Z - GUIDE_BOTTOM) % LOCK_PITCH)
# Full 80 mm guide shoes remain on the rails at both travel limits.
MIN_HINGE_Z = GUIDE_BOTTOM + 294.0
MAX_HINGE_Z = GUIDE_TOP - 220.0


def _axis_cylinder(radius, length, origin, sign):
    return cq.Solid.makeCylinder(radius, length, cq.Vector(*origin), cq.Vector(0, sign, 0))


def fixed_guide_parts():
    """The continuous rails and perforated racks are fixed to the lattice."""
    height = GUIDE_TOP - GUIDE_BOTTOM
    levels = [100 + i * (TOWER_HEIGHT - 140) / TOWER_BAY_COUNT
              for i in range(TOWER_BAY_COUNT + 1)]
    support_levels = [z for z in levels if GUIDE_BOTTOM + 12 <= z <= GUIDE_TOP - 12]
    rails, mounts, racks, rack_mounts = [], [], [], []
    for sign in (-1, 1):
        for x in GUIDE_X:
            rails.append(_box(x, sign * GUIDE_Y, (GUIDE_BOTTOM + GUIDE_TOP) / 2,
                              36, 20, height))
            # The guide brackets sit on the outer Y faces of the corner columns.
            mounts.extend(_box(x, sign * 298.5, z, 36, 13, 24) for z in support_levels)
        rack = _box(TOWER_CENTRE_X, sign * GUIDE_Y, (GUIDE_BOTTOM + GUIDE_TOP) / 2,
                    70, 20, height)
        hole_z = LOCK_FIRST_Z
        holes = []
        while hole_z <= GUIDE_TOP - LOCK_HOLE_RADIUS:
            holes.append(_axis_cylinder(LOCK_HOLE_RADIUS, 24,
                         (TOWER_CENTRE_X, sign * 303, hole_z), sign))
            hole_z += LOCK_PITCH
        rack = rack.cut(_compound(holes))
        racks.append(rack)
        # Ring chords end at Y=286; rack inner faces start at Y=305.
        rack_mounts.extend(_box(TOWER_CENTRE_X, sign * 295.5, z, 70, 19, 24)
                           for z in support_levels)
    yield "tower_carriage_guide_rails", _compound(rails), STEEL
    yield "tower_carriage_guide_brackets", _compound(mounts), FRAME
    yield "tower_carriage_lock_racks", _compound(racks), ACCENT
    yield "tower_carriage_rack_brackets", _compound(rack_mounts), FRAME


def _frame():
    members = []
    for z in (LOWER_FRAME_Z, UPPER_FRAME_Z):
        # Closed four-sided rings. Their clear opening surrounds the lattice.
        members.extend([
            _box(180, 0, z, 132, 670, 60),
            _box(-555, 0, z, 80, 670, 60),
            _box(-174.5, -365, z, 841, 60, 60),
            _box(-174.5, 365, z, 841, 60, 60),
        ])
    for x, dx in ((180, 132), (-555, 80)):
        for sign in (-1, 1):
            members.append(_box(x, sign * 365, (LOWER_FRAME_Z + UPPER_FRAME_Z) / 2,
                                dx, 60, UPPER_FRAME_Z - LOWER_FRAME_Z - 60))
    frame = members[0].fuse(*members[1:]).clean()
    # Lock pin passages go completely through the side beams.
    for sign in (-1, 1):
        frame = frame.cut(_axis_cylinder(11, 80,
                          (TOWER_CENTRE_X, sign * 330, LOWER_FRAME_Z), sign))
    return frame


def carriage_parts(lock_engaged=True):
    """Yield movable world-positioned parts; translate the entire group in Z.

    Unlock before moving. Lockable positions differ by LOCK_PITCH from HINGE_Z.
    Intentional contacts are welded ring/post joints, guide shoe/frame faces,
    short drive support/frame/pad/flange faces and actuator/frame faces. Guide
    sliding clearance is 1 mm per face; lock pin radial clearance is 2 mm.
    """
    yield "carriage_wrap_frame", _frame(), FRAME
    shoes = []
    for z in (LOWER_FRAME_Z, UPPER_FRAME_Z):
        for x in GUIDE_X:
            for sign in (-1, 1):
                # Outer edge lands exactly on the side beam inner face Y=335.
                shoe = _box(x, sign * 314.5, z, 62, 41, 80)
                # Open toward the mast so fixed guide support brackets pass
                # through. The opposite tower face supplies opposing capture.
                bore = _box(x, sign * 309, z, 38, 34, 82)
                shoes.append(shoe.cut(bore))
    yield "carriage_guide_shoes", _compound(shoes), CHARCOAL

    for side, sign in (("left", 1), ("right", -1)):
        pin_start = 305 if lock_engaged else 305 + LOCK_RETRACT_STROKE
        yield f"carriage_{side}_locking_pin", _axis_cylinder(LOCK_PIN_RADIUS, 115,
              (TOWER_CENTRE_X, sign * pin_start, LOWER_FRAME_Z), sign), ACCENT
        saddle = _box(TOWER_CENTRE_X, sign * 407.5, LOWER_FRAME_Z, 58, 25, 58)
        saddle = saddle.cut(_axis_cylinder(11, 27,
                              (TOWER_CENTRE_X, sign * 394, LOWER_FRAME_Z), sign))
        yield f"carriage_{side}_lock_saddle", saddle, EDGE
        barrel = _axis_cylinder(22, 130, (TOWER_CENTRE_X, sign * 420, LOWER_FRAME_Z), sign)
        barrel = barrel.cut(_axis_cylinder(11, 130,
                            (TOWER_CENTRE_X, sign * 420, LOWER_FRAME_Z), sign))
        cap = _axis_cylinder(22, 8, (TOWER_CENTRE_X, sign * 550, LOWER_FRAME_Z), sign)
        yield f"carriage_{side}_lock_actuator", barrel.fuse(cap), DARK

        y = sign * HINGE_OFFSET_Y
        interface_top = HINGE_Z - 50
        flange_bottom = interface_top - 134
        # Only a 30 mm high saddle and 10 mm mounting plate separate the
        # lower moving crossbeam from the drive flange: no ground pedestal.
        yield f"drive_{side}_short_support", _tube(HINGE_X, y, HINGE_Z - 224,
                                                    100, 110, 30, 6), FRAME
        yield f"drive_{side}_mount_plate", _box(HINGE_X, y, flange_bottom - 5,
                                                132, 142, 10), EDGE
        can = cq.Solid.makeCylinder(57, 104, cq.Vector(HINGE_X, y, flange_bottom + 10))
        yield f"drive_{side}_motor_body", can, CHARCOAL
        yield f"drive_{side}_flanges", _compound([
            cq.Solid.makeCylinder(66, 10, cq.Vector(HINGE_X, y, z))
            for z in (flange_bottom, interface_top - 20)]), STEEL
        service = _box(HINGE_X, y + 65 * sign, flange_bottom + 47, 48, 28, 54)
        yield f"drive_{side}_service_box", service.cut(can), FRAME
        yield f"drive_{side}_cooling_bands", _compound([
            cq.Workplane("XY").circle(59).circle(57).extrude(3)
            .translate((HINGE_X, y, flange_bottom + 28 + 11 * i)).val().cut(service)
            for i in range(7)]), DARK
        yield f"drive_{side}_interface", cq.Solid.makeCylinder(
            45, 10, cq.Vector(HINGE_X, y, interface_top - 10)), ACCENT
        yield f"drive_{side}_mount_bolts", _compound([
            _bolt(HINGE_X + dx, y + dy, flange_bottom, 4, 6)
            for dx in (-60, 60) for dy in (-58, 58)] + [
            _bolt(HINGE_X + 53 * math.cos(t), y + 53 * math.sin(t), interface_top - 10, 4, 5)
            for t in (math.pi / 4, 3 * math.pi / 4, 5 * math.pi / 4, 7 * math.pi / 4)]), STEEL


def check_carriage_geometry():
    """Boolean-check full fixed tower against locked and unlocked travel poses."""
    try:
        from .tower import tower_parts
    except ImportError:
        from tower import tower_parts

    def solids(parts):
        return [(name, s, s.BoundingBox()) for name, shape, _ in parts for s in shape.Solids()]

    def check_overlap(first, second):
        count = 0
        for name, a, ba in first:
            for other, b, bb in second:
                if any(min(getattr(ba, ax + "max"), getattr(bb, ax + "max")) -
                       max(getattr(ba, ax + "min"), getattr(bb, ax + "min")) <= 1e-7
                       for ax in "xyz"):
                    continue
                volume = a.intersect(b).Volume()
                if volume > 1e-3:
                    raise ValueError(f"Carriage collision {name}/{other}: {volume:.6f} mm^3")
                count += 1
        return count

    fixed_parts = list(tower_parts())
    fixed = solids(fixed_parts)
    locked = list(carriage_parts())
    candidates = check_overlap(fixed, solids(locked))
    # One second locked position verifies that the repeated rack holes are
    # usable, rather than a single cosmetic recess at the presentation pose.
    lower_locked = [(n, s.translate((0, 0, -1000)), c) for n, s, c in locked]
    candidates += check_overlap(fixed, solids(lower_locked))
    for hinge in (MIN_HINGE_Z, (MIN_HINGE_Z + MAX_HINGE_Z) / 2, MAX_HINGE_Z):
        shifted = [(n, s.translate((0, 0, hinge - HINGE_Z)), c)
                   for n, s, c in carriage_parts(lock_engaged=False)]
        candidates += check_overlap(fixed, solids(shifted))
    # Separately check every moving piece, including frame and drive internals.
    moving = solids(locked)
    for index, item in enumerate(moving):
        candidates += check_overlap([item], moving[index + 1:])
    by_name = {name: shape for name, shape, _ in locked}
    contacts = [("carriage_wrap_frame", "carriage_guide_shoes")]
    for side in ("left", "right"):
        contacts.extend([
            ("carriage_wrap_frame", f"drive_{side}_short_support"),
            (f"drive_{side}_short_support", f"drive_{side}_mount_plate"),
            (f"drive_{side}_mount_plate", f"drive_{side}_flanges"),
            (f"drive_{side}_flanges", f"drive_{side}_motor_body"),
            (f"drive_{side}_flanges", f"drive_{side}_interface"),
            ("carriage_wrap_frame", f"carriage_{side}_lock_saddle"),
            (f"carriage_{side}_lock_saddle", f"carriage_{side}_lock_actuator"),
        ])
    for first, second in contacts:
        if by_name[first].distance(by_name[second]) > 1e-6:
            raise ValueError(f"Disconnected carriage joint: {first}/{second}")
    for shoe in by_name["carriage_guide_shoes"].Solids():
        if by_name["carriage_wrap_frame"].distance(shoe) > 1e-6:
            raise ValueError("A guide shoe is disconnected from the wrap frame")
    fixed_by_name = {name: shape for name, shape, _ in fixed_parts}
    guide_gap = fixed_by_name["tower_carriage_guide_rails"].distance(by_name["carriage_guide_shoes"])
    if not math.isclose(guide_gap, 1, abs_tol=1e-6):
        raise ValueError(f"Guide running clearance is {guide_gap:g}, expected 1 mm")
    for side in ("left", "right"):
        pin_gap = fixed_by_name["tower_carriage_lock_racks"].distance(by_name[f"carriage_{side}_locking_pin"])
        if not math.isclose(pin_gap, 2, abs_tol=1e-6):
            raise ValueError(f"Lock pin radial clearance is {pin_gap:g}, expected 2 mm")
    print(f"Carriage: 2 locked + 3 unlocked travel poses clear; {candidates} solid intersections; "
          f"{len(contacts)} contact joints; hinge travel {MIN_HINGE_Z:g}..{MAX_HINGE_Z:g} mm")


if __name__ == "__main__":
    check_carriage_geometry()
