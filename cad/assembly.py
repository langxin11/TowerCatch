"""Build the TowerCatch appearance assembly. CAD lengths are in millimetres."""
from __future__ import annotations

import math
from dataclasses import dataclass
from itertools import chain, combinations, product
from pathlib import Path

import cadquery as cq
from cadquery.occ_impl.assembly import toCAF
from OCP.Message import Message_ProgressRange
from OCP.RWGltf import RWGltf_CafWriter
from OCP.TCollection import TCollection_AsciiString
from OCP.TColStd import TColStd_IndexedDataMapOfStringString
from OCP.XCAFDoc import XCAFDoc_DocumentTool

from arms import arm_parts
from carriage import LOCK_PITCH, MAX_HINGE_Z, MIN_HINGE_Z, carriage_parts, check_carriage_geometry
from catch_geometry import (
    BOOSTER_HEIGHT, BOOSTER_X, CATCH_FOOT_RADIUS, CATCH_HEIGHT_FRACTION, COLUMN_PITCH,
    HINGE_OFFSET_Y, HINGE_X, HINGE_Z, OPEN_ANGLE_RAD, SEATED_BOOSTER_Z,
    SHELL_RADIUS, TOWER_BASE_WIDTH, TOWER_CENTRE_X, TOWER_HEIGHT,
)
from rocket import rocket_envelope, rocket_parts
from tower import tower_parts

ROOT = Path(__file__).resolve().parents[1]
EXPORTS = ROOT / "cad/exports"
OPEN_LIFT_MM = 120.0


def component(name, parts):
    group = cq.Assembly(name=name)
    for label, shape, hex_color in parts:
        rgb = bytes.fromhex(hex_color.removeprefix("#"))
        group.add(shape, name=label, color=cq.Color(*(c / 255 for c in rgb), 1))
    return group


def place(pose, groups, *, carriage_delta_z=0, booster_offset_x=0):
    """The parallel pose is seated; the open pose shows the vehicle approaching."""
    if pose not in ("parallel", "open"):
        raise ValueError(f"Unknown CAD pose: {pose}")
    if not math.isfinite(carriage_delta_z) or not MIN_HINGE_Z <= HINGE_Z + carriage_delta_z <= MAX_HINGE_Z:
        raise ValueError("Requested carriage height is outside the guide travel")
    if not math.isfinite(booster_offset_x):
        raise ValueError("Booster X offset must be finite")
    angle = math.degrees(OPEN_ANGLE_RAD) if pose == "open" else 0
    booster_z = SEATED_BOOSTER_Z + carriage_delta_z + (OPEN_LIFT_MM if pose == "open" else 0)
    if booster_z - BOOSTER_HEIGHT / 2 < -1e-7:
        raise ValueError("Requested loaded pose places the booster below ground")
    assembly = cq.Assembly(name=f"TowerCatch_{pose}")
    assembly.add(groups["tower"])
    assembly.add(groups["carriage"], loc=cq.Location((0, 0, carriage_delta_z)))
    for side, sign in (("left", 1), ("right", -1)):
        hinge = (HINGE_X, sign * HINGE_OFFSET_Y, HINGE_Z + carriage_delta_z)
        loc = cq.Location(hinge, (0, 0, sign), angle)
        assembly.add(groups[f"{side}_arm"], loc=loc)
    assembly.add(groups["rocket"], loc=cq.Location((BOOSTER_X + booster_offset_x, 0, booster_z)))
    return assembly


def components(*, lock_engaged=True):
    return {
        "tower": component("tower", tower_parts()),
        "carriage": component("carriage", carriage_parts(lock_engaged=lock_engaged)),
        "left_arm": component("left_arm", arm_parts("left")),
        "right_arm": component("right_arm", arm_parts("right")),
        "rocket": component("booster", rocket_parts()),
    }


def build(pose="parallel", *, carriage_delta_z=0, lock_engaged=True, booster_offset_x=0):
    if lock_engaged and not math.isclose(carriage_delta_z / LOCK_PITCH,
                                        round(carriage_delta_z / LOCK_PITCH), abs_tol=1e-8):
        raise ValueError(f"Retract the locks between the {LOCK_PITCH:g} mm locking positions")
    return place(pose, components(lock_engaged=lock_engaged), carriage_delta_z=carriage_delta_z,
                 booster_offset_x=booster_offset_x)


def check_arm_sweep(groups):
    """Sample the CAD transition with arm angle and booster lift interpolated together."""
    for fraction in (0.25, 0.5, 0.75):
        assembly = cq.Assembly(name=f"Arm_sweep_{fraction:.0%}")
        assembly.add(groups["tower"])
        assembly.add(groups["carriage"])
        assembly.add(
            groups["rocket"], loc=cq.Location((BOOSTER_X, 0, SEATED_BOOSTER_Z + OPEN_LIFT_MM * fraction))
        )
        for side, sign in (("left", 1), ("right", -1)):
            hinge = (HINGE_X, sign * HINGE_OFFSET_Y, HINGE_Z)
            angle = math.degrees(OPEN_ANGLE_RAD * fraction)
            assembly.add(groups[f"{side}_arm"], loc=cq.Location(hinge, (0, 0, sign), angle))
        check_tower_joints(assembly, check_fixed=False)


def check_root_joints(side, parts):
    """Check that each new plate touches its intended rotating neighbours face-to-face."""
    heel = parts[f"{side}_root_deep_heel"]
    brace = parts[f"{side}_root_diagonal_brace"]
    chord = parts[f"{side}_lower_chord"]
    web = parts[f"{side}_perforated_structural_web"]
    for plate in (heel, brace):
        if not plate.isValid() or len(plate.Solids()) != 1:
            raise ValueError(f"{side} reinforcement is not a valid solid")
        for name, peer in parts.items():
            if peer is plate or plate.BoundingBox().wrapped.Distance(peer.BoundingBox().wrapped) > 1e-6:
                continue
            if sum(s.Volume() for s in plate.intersect(peer).Solids()) > 1e-4:
                raise ValueError(f"{side} reinforcement overlaps {name}")
    for label, a, b in (("heel/web", heel, web), ("heel/chord", heel, chord),
                        ("brace/chord", brace, chord), ("heel/brace", heel, brace)):
        joined = a.fuse(b)
        area = (a.Area() + b.Area() - joined.Area()) / 2
        if len(joined.Solids()) != 1 or area < 1e-4:
            raise ValueError(f"{side} root joint {label} has no common face")
        print(f"{side} root {label}: common face {area:.2f} mm²")


def nearest_clearance(shape, obstacles):
    """Use bounding-box distance as a lower bound; return the nearest exact solid distance."""
    bounds = shape.BoundingBox().wrapped
    candidates = sorted((bounds.Distance(box), i) for i, (_, _, box) in enumerate(obstacles))
    nearest, nearest_name = math.inf, None
    for lower_bound, i in candidates:
        if lower_bound >= nearest:
            break
        name, peer, _ = obstacles[i]
        distance = shape.distance(peer)
        if distance < nearest:
            nearest, nearest_name = distance, name
    return nearest, nearest_name


def check_root_sweep(groups):
    """Verify coaxial bearing clearances and bound cantilevered root sweep through full opening."""
    def obstacles(group):
        result = []
        for shape, name, loc, _ in group:
            solid = shape.moved(loc)
            result.append((name.rsplit("/", 1)[-1], solid, solid.BoundingBox().wrapped))
        return result

    tower, carriage, rocket = (obstacles(groups[k]) for k in ("tower", "carriage", "rocket"))
    carriage_by_name = {n: s for n, s, _ in carriage}
    steps = 12
    coaxial_mask = cq.Solid.makeCylinder(68.1, 300, cq.Vector(0, 0, -250))
    for side, sign in (("left", 1), ("right", -1)):
        parts = {n: s for n, s, _ in obstacles(groups[f"{side}_arm"])}
        check_root_joints(side, parts)
        heel = parts[f"{side}_root_deep_heel"]
        brace = parts[f"{side}_root_diagonal_brace"]
        # Coaxial collar (r<=64 mm) is rotationally invariant; check its 1 mm bearing gap.
        lower_bearing = carriage_by_name[f"drive_{side}_lower_bearing_ring"]
        upper_bearing = carriage_by_name[f"drive_{side}_upper_bearing_ring"]
        placed_heel = heel.moved(cq.Location((HINGE_X, sign * HINGE_OFFSET_Y, HINGE_Z)))
        placed_bolt = parts[f"{side}_hub_bolt_01"].moved(
            cq.Location((HINGE_X, sign * HINGE_OFFSET_Y, HINGE_Z))
        )
        lower_gap = placed_heel.distance(lower_bearing)
        upper_gap = placed_bolt.distance(upper_bearing)
        if not (math.isclose(lower_gap, 1.0, abs_tol=1e-4) and math.isclose(upper_gap, 1.0, abs_tol=1e-4)):
            raise ValueError(
                f"{side} coaxial bearing gaps: lower={lower_gap:.3f} mm, upper={upper_gap:.3f} mm"
            )
        print(f"{side} coaxial frame bearings: lower gap {lower_gap:.2f} mm, upper gap {upper_gap:.2f} mm")

        root = cq.Compound.makeCompound([heel.cut(coaxial_mask), brace])
        box = root.BoundingBox()
        radius = math.hypot(max(abs(box.xmin), abs(box.xmax)), max(abs(box.ymin), abs(box.ymax)))
        # Any point moves at most this chord length from its nearest sampled pose.
        angular_allowance = 2 * radius * math.sin(OPEN_ANGLE_RAD / (4 * steps))
        minimum = {k: (math.inf, None) for k in ("tower", "carriage", "booster")}
        for i in range(steps + 1):
            fraction = i / steps
            rotation = cq.Location((HINGE_X, sign * HINGE_OFFSET_Y, HINGE_Z), (0, 0, sign),
                                   math.degrees(OPEN_ANGLE_RAD * fraction))
            moved = root.moved(rotation)
            # Query in the rocket's frame so the fixed B-reps and their bounds can be reused.
            relative = moved.translate((-BOOSTER_X, 0, -SEATED_BOOSTER_Z - OPEN_LIFT_MM*fraction))
            for kind, part, peers in (("tower", moved, tower), ("carriage", moved, carriage),
                                      ("booster", relative, rocket)):
                gap, name = nearest_clearance(part, peers)
                if gap < minimum[kind][0]:
                    minimum[kind] = (gap, name)
        for kind, (gap, name) in minimum.items():
            allowance = angular_allowance + (OPEN_LIFT_MM/(2*steps) if kind == "booster" else 0.0)
            if gap <= allowance:
                raise ValueError(f"{side} root: clearance to {name} unresolved between sampled poses")
            print(f"{side} root vs {kind} ({name}): sampled {gap:.2f} mm, sweep bound {gap-allowance:.2f} mm")


def check_tower_joints(assembly, *, check_fixed=True):
    """Check the arms against the tower, carriage and complete booster, plus lattice joints."""
    lattice = {"tower_diagonal_braces", "tower_joint_tabs", "tower_joint_fasteners",
               "tower_horizontal_rings", "tower_rhs_columns"}
    solids, arms, booster, lattice_solids = [], [], [], []
    for shape, path, loc, _ in assembly:
        name = path.rsplit("/", 1)[-1]
        if "/tower/" in path or "/carriage/" in path:
            checked = name in lattice
            for index, solid in enumerate(shape.moved(loc).Solids()):
                entry = (f"{name}[{index}]", solid, solid.BoundingBox(), checked)
                solids.append(entry)
                if checked:
                    lattice_solids.append(entry)
        elif "/left_arm/" in path or "/right_arm/" in path:
            moving = shape.moved(loc)
            arms.append((name, moving, moving.BoundingBox(), True))
        elif "/booster/" in path:
            moving = shape.moved(loc)
            booster.append((name, moving, moving.BoundingBox(), True))

    if not any(s[3] for s in solids):
        raise ValueError("Tower lattice missing from assembly")
    if not arms:
        raise ValueError("Moving arm geometry missing from assembly")
    fixed_pairs = combinations(lattice_solids, 2) if check_fixed else ()
    left = [part for part in arms if part[0].startswith("left_")]
    right = [part for part in arms if part[0].startswith("right_")]
    pairs = chain(fixed_pairs, product(solids, arms), product(booster, arms), product(left, right))
    candidates = 0
    for (name, solid, a, checked), (other, peer, b, other_checked) in pairs:
        if not (checked or other_checked):
            continue
        if (min(a.xmax, b.xmax) - max(a.xmin, b.xmin) <= 1e-7 or
                min(a.ymax, b.ymax) - max(a.ymin, b.ymin) <= 1e-7 or
                min(a.zmax, b.zmax) - max(a.zmin, b.zmin) <= 1e-7):
            continue
        candidates += 1
        volume = sum(piece.Volume() for piece in solid.intersect(peer).Solids())
        if volume > 1e-3:
            raise ValueError(f"Assembly interference: {name} / {other}: {volume:.6f} mm³")
    print(
        f"{assembly.name}: {len(arms)} arm parts, {len(booster)} booster parts, "
        f"{candidates} intersection checks passed"
    )


@dataclass(frozen=True)
class SeatMeasurement:
    area: float
    x_min_gap: float
    x_max_gap: float
    y_min_gap: float
    y_max_gap: float


def measure_seat(foot, rail):
    """Measure face contact and four signed edge margins on the actual placed solids (mm)."""
    bottom = min(foot.Faces(), key=lambda face: face.Center().z)
    top = max(rail.Faces(), key=lambda face: face.Center().z)
    f, r = bottom.BoundingBox(), top.BoundingBox()
    expected = math.pi * CATCH_FOOT_RADIUS**2
    if f.zlen > 1e-5 or r.zlen > 1e-5 or abs(f.zmin - r.zmax) > 1e-5:
        raise ValueError("Foot underside and rail top are not horizontal and coplanar")
    area = bottom.intersect(top).Area()
    if not (
        math.isclose(bottom.Area(), expected, abs_tol=1e-4)
        and math.isclose(area, expected, abs_tol=1e-4)
    ):
        raise ValueError(f"Rail supports {area:.3f} of the required {expected:.3f} mm² footprint")
    gaps = (f.xmin - r.xmin, r.xmax - f.xmax, f.ymin - r.ymin, r.ymax - f.ymax)
    if min(gaps) < -1e-5 or sum(s.Volume() for s in foot.intersect(rail).Solids()) > 1e-4:
        raise ValueError("Foot overhangs or penetrates the flat rail")
    return SeatMeasurement(area, *gaps)


def check_seats(assembly):
    """Check both feet and side liners at three longitudinal offsets from the centered seat."""
    placed = {name.split("/")[-1]: shape.moved(loc) for shape, name, loc, _ in assembly}
    if not math.isclose(placed["tower_crown"].BoundingBox().zmax, TOWER_HEIGHT, abs_tol=1e-4):
        raise ValueError("Tower crown does not match the design height")
    base = placed["tower_base_rails"].BoundingBox()
    if any(abs(span - TOWER_BASE_WIDTH) > 1e-4 for span in (base.xlen, base.ylen)):
        raise ValueError("Tower footprint does not match the square base dimensions")
    column_centres = sorted((s.BoundingBox().center.x, s.BoundingBox().center.y)
                            for s in placed["tower_rhs_columns"].Solids())
    expected = [(TOWER_CENTRE_X + x * COLUMN_PITCH / 2, y * COLUMN_PITCH / 2)
                for x in (-1, 1) for y in (-1, 1)]
    if len(column_centres) != 4 or any(min(math.dist(p, q) for q in column_centres) > 1e-4 for p in expected):
        raise ValueError("Tower columns do not form the specified square grid")
    tank = placed["booster_upper_tank"]
    for side, sign in (("left", 1), ("right", -1)):
        foot = placed[f"booster_{side}_catch_foot"]
        rail = placed[f"{side}_bearing_rail"]
        box = rail.BoundingBox()
        measured_ratio = box.zmax / placed["tower_crown"].BoundingBox().zmax
        if not math.isclose(measured_ratio, CATCH_HEIGHT_FRACTION, abs_tol=1e-8):
            raise ValueError(f"{side} bearing rail is not at 3/4 of measured tower height")
        if abs(box.center.x - BOOSTER_X) > 1e-5 or abs(box.center.y - sign * HINGE_OFFSET_Y) > 1e-5:
            raise ValueError(f"{side} flat rail is not centered at the nominal footprint")
        liner = placed[f"{side}_shell_buffer"]
        # Crossed cylinders make a nominal point contact, not a shell-fitting
        # area. Longitudinal offsets retain that tangency along the cassette.
        for offset in (-80, 0, 80):
            shifted_tank = tank.translate((offset, 0, 0))
            point = cq.Vertex.makeVertex(BOOSTER_X + offset, sign * SHELL_RADIUS, HINGE_Z)
            if (liner.distance(shifted_tank) > 1e-5
                    or liner.distance(point) > 1e-5
                    or shifted_tank.distance(point) > 1e-5
                    or sum(s.Volume() for s in liner.intersect(shifted_tank).Solids()) > 1e-4):
                raise ValueError(f"{side} buffer tangency failed at X offset {offset} mm")
            m = measure_seat(foot.translate((offset, 0, 0)), rail)
            print(
                f"{side:5} dx={offset:+3d} mm | Z {box.zmax:.1f} mm | contact {m.area:.3f} mm² | "
                f"X edges {m.x_min_gap:.1f}/{m.x_max_gap:.1f} mm | "
                f"Y edges {m.y_min_gap:.1f}/{m.y_max_gap:.1f} mm"
            )


def export_glb(assembly, path):
    # glTF uses metres and +Y up. Define the CAD document's millimetre unit
    # explicitly so both the meshes and their instance translations convert.
    scene = cq.Assembly(name="TowerCatch")
    scene.add(assembly, loc=cq.Location((0, 0, 0), (1, 0, 0), -90))
    _, doc = toCAF(scene, True, True, 0.1, 0.1)
    XCAFDoc_DocumentTool.SetLengthUnit_s(doc, 0.001)
    writer = RWGltf_CafWriter(TCollection_AsciiString(str(path)), True)
    if not writer.Perform(doc, TColStd_IndexedDataMapOfStringString(), Message_ProgressRange()):
        raise OSError(f"Could not write {path}")


def export():
    groups = components()
    parallel = place("parallel", groups)
    opened = place("open", groups)
    check_tower_joints(parallel)
    check_tower_joints(opened, check_fixed=False)
    for dx in (-80, 80):
        shifted = place("parallel", groups, booster_offset_x=dx)
        check_tower_joints(shifted, check_fixed=False)
    check_seats(parallel)
    check_carriage_geometry()
    check_arm_sweep(groups)
    check_root_sweep(groups)
    parts_dir = EXPORTS / "parts"
    parts_dir.mkdir(parents=True, exist_ok=True)
    for pose, assembly in (("parallel", parallel), ("open", opened)):
        assembly.export(str(EXPORTS / f"TowerCatch_{pose}.step"))
        export_glb(assembly, EXPORTS / f"TowerCatch_{pose}.glb")

    # Export the moving modules BEFORE their assembly placements are applied.
    for name, group in groups.items():
        for ext in ("step", "stl"):
            group.export(str(parts_dir / f"{name}.{ext}"))
    for name, obj in (
        ("catch_bracket", groups["rocket"].objects["booster_left_catch_bracket"].obj),
        ("catch_foot", groups["rocket"].objects["booster_left_catch_foot"].obj),
        ("bearing_rail", groups["left_arm"].objects["left_bearing_rail"].obj),
        ("shell_buffer", groups["left_arm"].objects["left_shell_buffer"].obj),
        ("rocket_envelope", rocket_envelope()),
    ):
        shape = obj.val() if isinstance(obj, cq.Workplane) else obj
        centered = shape.translate(shape.BoundingBox().center.multiply(-1))
        for ext in ("step", "stl"):
            cq.exporters.export(centered, str(parts_dir / f"{name}.{ext}"))


if __name__ == "__main__":
    export()
