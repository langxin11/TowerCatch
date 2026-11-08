"""Build the TowerCatch appearance assembly. CAD lengths are in millimetres."""
from __future__ import annotations

import math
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
    BOOSTER_HEIGHT, BOOSTER_X, CATCH_HEIGHT_FRACTION, COLUMN_PITCH, HINGE_OFFSET_Y, HINGE_X, HINGE_Z, OPEN_ANGLE_RAD,
    RAIL_HALF_WIDTH, RAIL_TOP_Z, SEATED_BOOSTER_Z, SHELL_RADIUS, TOWER_BASE_WIDTH, TOWER_CENTRE_X, TOWER_HEIGHT,
)
from rocket import rocket_envelope, rocket_parts
from tower import tower_parts

ROOT = Path(__file__).resolve().parents[1]
EXPORTS = ROOT / "cad/exports"


def component(name, parts):
    group = cq.Assembly(name=name)
    for label, shape, hex_color in parts:
        rgb = bytes.fromhex(hex_color.removeprefix("#"))
        group.add(shape, name=label, color=cq.Color(*(c / 255 for c in rgb), 1))
    return group


def place(pose, groups, *, carriage_delta_z=0):
    """The parallel pose is seated; the open pose shows the vehicle approaching."""
    if pose not in ("parallel", "open"):
        raise ValueError(f"Unknown CAD pose: {pose}")
    if not math.isfinite(carriage_delta_z) or not MIN_HINGE_Z <= HINGE_Z + carriage_delta_z <= MAX_HINGE_Z:
        raise ValueError("Requested carriage height is outside the guide travel")
    angle = math.degrees(OPEN_ANGLE_RAD) if pose == "open" else 0
    booster_z = SEATED_BOOSTER_Z + carriage_delta_z + (120 if pose == "open" else 0)
    if booster_z - BOOSTER_HEIGHT / 2 < -1e-7:
        raise ValueError("Requested loaded pose places the booster below ground")
    assembly = cq.Assembly(name=f"TowerCatch_{pose}")
    assembly.add(groups["tower"])
    assembly.add(groups["carriage"], loc=cq.Location((0, 0, carriage_delta_z)))
    for side, sign in (("left", 1), ("right", -1)):
        hinge = (HINGE_X, sign * HINGE_OFFSET_Y, HINGE_Z + carriage_delta_z)
        loc = cq.Location(hinge, (0, 0, sign), angle)
        assembly.add(groups[f"{side}_arm"], loc=loc)
    assembly.add(groups["rocket"], loc=cq.Location((BOOSTER_X, 0, booster_z)))
    return assembly


def components(*, lock_engaged=True):
    return {
        "tower": component("tower", tower_parts()),
        "carriage": component("carriage", carriage_parts(lock_engaged=lock_engaged)),
        "left_arm": component("left_arm", arm_parts("left")),
        "right_arm": component("right_arm", arm_parts("right")),
        "rocket": component("booster", rocket_parts()),
    }


def build(pose="parallel", *, carriage_delta_z=0, lock_engaged=True):
    if lock_engaged and not math.isclose(carriage_delta_z / LOCK_PITCH,
                                        round(carriage_delta_z / LOCK_PITCH), abs_tol=1e-8):
        raise ValueError(f"Retract the locks between the {LOCK_PITCH:g} mm locking positions")
    return place(pose, components(lock_engaged=lock_engaged), carriage_delta_z=carriage_delta_z)


def check_arm_sweep(groups):
    """Sample intermediate opening angles against the tower and carriage."""
    for fraction in (0.25, 0.5, 0.75):
        assembly = cq.Assembly(name=f"Arm_sweep_{fraction:.0%}")
        assembly.add(groups["tower"])
        assembly.add(groups["carriage"])
        for side, sign in (("left", 1), ("right", -1)):
            hinge = (HINGE_X, sign * HINGE_OFFSET_Y, HINGE_Z)
            angle = math.degrees(OPEN_ANGLE_RAD * fraction)
            assembly.add(groups[f"{side}_arm"], loc=cq.Location(hinge, (0, 0, sign), angle))
        check_tower_joints(assembly, check_fixed=False)


def check_tower_joints(assembly, *, check_fixed=True):
    """Check arm clearance to the fixed tower and moving frame, plus lattice joints."""
    lattice = {"tower_diagonal_braces", "tower_joint_tabs", "tower_joint_fasteners",
               "tower_horizontal_rings", "tower_rhs_columns"}
    solids, arms, lattice_solids = [], [], []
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

    if not any(s[3] for s in solids):
        raise ValueError("Tower lattice missing from assembly")
    if not arms:
        raise ValueError("Moving arm geometry missing from assembly")
    fixed_pairs = combinations(lattice_solids, 2) if check_fixed else ()
    candidates = 0
    for (name, solid, a, checked), (other, peer, b, other_checked) in chain(fixed_pairs, product(solids, arms)):
        if not (checked or other_checked):
            continue
        if (min(a.xmax, b.xmax) - max(a.xmin, b.xmin) <= 1e-7 or
                min(a.ymax, b.ymax) - max(a.ymin, b.ymin) <= 1e-7 or
                min(a.zmax, b.zmax) - max(a.zmin, b.zmin) <= 1e-7):
            continue
        candidates += 1
        volume = sum(piece.Volume() for piece in solid.intersect(peer).Solids())
        if volume > 1e-3:
            raise ValueError(f"Tower interference: {name} / {other}: {volume:.6f} mm³")
    print(f"{assembly.name}: {len(solids)} tower/carriage solids, {len(arms)} arm parts, {candidates} intersection checks passed")


def check_seats(assembly):
    """Measure the tower crown, both pin seats, and the side liners on the seated solids."""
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
    z = HINGE_Z + RAIL_TOP_Z
    for side, sign in (("left", 1), ("right", -1)):
        pin = placed[f"booster_{side}_catch_pin"]
        rail = placed[f"{side}_bearing_rail"]
        measured_ratio = rail.BoundingBox().zmax / placed["tower_crown"].BoundingBox().zmax
        if not math.isclose(measured_ratio, CATCH_HEIGHT_FRACTION, abs_tol=1e-8):
            raise ValueError(f"{side} bearing rail is not at 3/4 of measured tower height")
        y = sign * HINGE_OFFSET_Y
        line = cq.Edge.makeLine((BOOSTER_X, y - RAIL_HALF_WIDTH, z),
                                (BOOSTER_X, y + RAIL_HALF_WIDTH, z))
        edges = line.intersect(pin).intersect(rail).Edges()
        length = sum(edge.Length() for edge in edges)
        if (not math.isclose(length, 2 * RAIL_HALF_WIDTH, abs_tol=1e-4)
                or pin.intersect(rail).Volume() > 1e-4):
            raise ValueError(f"{side} pin does not seat cleanly across the rail: {length:g} mm")
        print(f"{side} seated contact length: {length:.3f} mm, elevation: {z:.3f} mm")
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
            shifted_pin = pin.translate((offset, 0, 0))
            shifted_line = line.translate((offset, 0, 0))
            seat_length = sum(e.Length() for e in shifted_line.intersect(shifted_pin).intersect(rail).Edges())
            if not math.isclose(seat_length, 2 * RAIL_HALF_WIDTH, abs_tol=1e-4):
                raise ValueError(f"{side} shifted pin no longer seats at X offset {offset} mm")
        print(f"{side}: rail height {measured_ratio:.1%}; buffer tangency / pin seats checked at X=-80, 0, +80 mm")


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
    check_seats(parallel)
    check_carriage_geometry()
    check_arm_sweep(groups)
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
        ("catch_pin", groups["rocket"].objects["booster_left_catch_pin"].obj),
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
