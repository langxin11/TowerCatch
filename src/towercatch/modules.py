"""Modular MuJoCo MjSpec submodules for arena, catch tower, booster, and quadrotor."""

from __future__ import annotations

from dataclasses import dataclass
from xml.etree import ElementTree as ET

import mujoco
import numpy as np

BOOSTER_MASS = 12.0
BOOSTER_INERTIA = np.array([4.05, 4.05, 0.094])
DRONE_MASS = 4.0
DRONE_Z = 1.12
DRONE_INERTIA = np.array([0.42, 0.42, 0.78])
HUBS = 0.52 * np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]])
DISK_RADIUS = 0.27
YAW_LEVERS = np.array([0.018, -0.018, 0.018, -0.018])
MAX_ROTOR_N = 65.0
MM = 0.001

_CONTACT_DEFAULTS = dict(
    solref=".012 1",
    solimp=".95 .99 .001",
    friction=".7 .003 .001",
    condim="3",
    mass="0",
)


def _vec(values) -> str:
    return " ".join(f"{v:.10g}" for v in values)


def _mm(values) -> str:
    return _vec(np.asarray(values, dtype=float) * MM)


@dataclass(frozen=True)
class SceneAssemblyConfig:
    """Composable MuJoCo assembly specification combining tower, booster, and quadrotor."""

    dt: float = 0.001
    with_tower: bool = True
    with_quadrotor: bool = True
    with_booster: bool = True
    booster_mass: float = BOOSTER_MASS
    drone_mass: float = DRONE_MASS
    start_pos: tuple[float, float, float] = (0.0, 0.0, 2.5)
    model_name: str = "TowerCatch Modular Scene"


def make_arena_spec(
    *,
    dt: float = 0.001,
    start_pos: tuple[float, float, float] | np.ndarray = (0.0, 0.0, 2.5),
    ground_collision: bool = True,
    cone_elliptic: bool = True,
    model_name: str = "TowerCatch Modular Scene",
) -> mujoco.MjSpec:
    """Build the world arena MjSpec with ground plane, tower mount, and craft spawn site."""
    root = ET.Element("mujoco", model=model_name)
    ET.SubElement(root, "compiler", angle="radian", autolimits="true")
    ET.SubElement(ET.SubElement(root, "visual"), "global", offwidth="1920", offheight="1080")
    opt_attrs = dict(timestep=str(dt), gravity="0 0 -9.81", integrator="implicitfast")
    if cone_elliptic:
        opt_attrs.update(cone="elliptic", iterations="80")
    ET.SubElement(root, "option", **opt_attrs)
    if ground_collision:
        default = ET.SubElement(root, "default")
        ET.SubElement(default, "geom", **_CONTACT_DEFAULTS)
    world = ET.SubElement(root, "worldbody")
    ground_attrs = dict(name="ground", type="plane", size="5 5 .1")
    if not ground_collision:
        ground_attrs.update(contype="0", conaffinity="0")
    ET.SubElement(world, "geom", **ground_attrs)
    ET.SubElement(world, "site", name="tower_mount", pos="0 0 0", size="0.003")
    ET.SubElement(world, "site", name="craft_spawn", pos=_vec(start_pos), size="0.003")
    return mujoco.MjSpec.from_string(ET.tostring(root, encoding="unicode"))


def make_tower_spec() -> mujoco.MjSpec:
    """Build an independent MjSpec submodule for the dual catch arms, rails, and buffers."""
    from .rail import geometry as cad

    root = ET.Element("mujoco", model="towercatch_tower_module")
    ET.SubElement(root, "compiler", angle="radian", autolimits="true")
    default = ET.SubElement(root, "default")
    ET.SubElement(default, "geom", **_CONTACT_DEFAULTS)
    assets = ET.SubElement(root, "asset")
    world = ET.SubElement(root, "worldbody")
    actuators = ET.SubElement(root, "actuator")

    top, middle = cad.RAIL_TOP_Z, cad.RAIL_CENTER_X
    half = cad.RAIL_FLAT_LENGTH / 2
    radius = 100.0
    center = cad.SHELL_RADIUS - cad.HINGE_OFFSET_Y + radius

    for side, sign in cad.SIDES:
        arm = ET.SubElement(
            world,
            "body",
            name=f"arm_{side}",
            pos=_mm((cad.HINGE_X, sign * cad.HINGE_OFFSET_Y, cad.HINGE_Z)),
        )
        ET.SubElement(
            arm,
            "joint",
            name=f"hinge_{side}",
            type="hinge",
            axis=_vec((0, 0, sign)),
            range="-.02 .65",
            damping="1",
            armature=".02",
        )
        ET.SubElement(arm, "inertial", pos=".72 0 0", mass="5", diaginertia=".012 .88 .88")
        ET.SubElement(actuators, "motor", name=f"motor_{side}", joint=f"hinge_{side}", ctrlrange="-120 120")
        ET.SubElement(
            arm,
            "site",
            name=f"rail_frame_{side}",
            pos=_mm((middle, 0, top)),
            xyaxes=f"1 0 0 0 0 {sign}",
            size="0.003",
        )
        ET.SubElement(
            arm,
            "geom",
            name=f"seat_{side}",
            type="box",
            pos=_mm((middle, 0, top - 6)),
            size=_mm((half, cad.RAIL_HALF_WIDTH, 6)),
        )
        for end, x_inner, x_outer in (
            ("entry", middle - half, middle - half - 120),
            ("exit", middle + half, middle + half + 130),
        ):
            name = f"ramp_{end}_{side}"
            vertices = [
                (x, y, z)
                for y in (-cad.RAIL_HALF_WIDTH, cad.RAIL_HALF_WIDTH)
                for x, z in (
                    (x_inner, top - 12),
                    (x_inner, top),
                    (x_outer, top + 10),
                    (x_outer, top - 2),
                )
            ]
            ET.SubElement(assets, "mesh", name=name, vertex=_mm(np.ravel(vertices)))
            ET.SubElement(arm, "geom", name=name, type="mesh", mesh=name)

        vertices = []
        for x in (middle - 250, middle + 250):
            for z in np.linspace(-32.5, 32.5, 17):
                y = center - np.sqrt(radius**2 - z**2)
                vertices.append((x, sign * y, z))
            vertices.extend([(x, sign * (-35), -32.5), (x, sign * (-35), 32.5)])
        buf_name = f"buffer_{side}"
        ET.SubElement(assets, "mesh", name=buf_name, vertex=_mm(np.ravel(vertices)))
        ET.SubElement(arm, "geom", name=buf_name, type="mesh", mesh=buf_name)

    return mujoco.MjSpec.from_string(ET.tostring(root, encoding="unicode"))


def make_booster_spec(*, mass: float = BOOSTER_MASS, collide: bool = True) -> mujoco.MjSpec:
    """Build an independent MjSpec submodule for the first-stage booster and catch feet."""
    from .rail import geometry as cad

    scale = mass / BOOSTER_MASS
    root = ET.Element("mujoco", model="towercatch_booster_module")
    ET.SubElement(root, "compiler", angle="radian", autolimits="true")
    if collide:
        default = ET.SubElement(root, "default")
        ET.SubElement(default, "geom", **_CONTACT_DEFAULTS)
    world = ET.SubElement(root, "worldbody")
    booster = ET.SubElement(world, "body", name="booster", pos="0 0 0")
    ET.SubElement(
        booster,
        "inertial",
        pos="0 0 0",
        mass=str(mass),
        diaginertia=_vec(BOOSTER_INERTIA * scale),
    )
    shell_attrs = dict(
        name="shell",
        type="cylinder",
        size=_mm((cad.SHELL_RADIUS, cad.BOOSTER_HEIGHT / 2)),
    )
    if not collide:
        shell_attrs.update(contype="0", conaffinity="0")
    ET.SubElement(booster, "geom", **shell_attrs)
    ET.SubElement(booster, "site", name="drone_mount", pos=_vec((0, 0, DRONE_Z)), size="0.003")

    if collide:
        z = cad.CATCH_FOOT_BOTTOM_Z + cad.CATCH_FOOT_HEIGHT / 2
        reach = cad.CATCH_FOOT_OFFSET_Y + cad.CATCH_FOOT_RADIUS - cad.SHELL_RADIUS
        for side, sign in cad.SIDES:
            ET.SubElement(
                booster,
                "geom",
                name=f"foot_{side}",
                type="cylinder",
                pos=_mm((0, sign * cad.CATCH_FOOT_OFFSET_Y, z)),
                size=_mm((cad.CATCH_FOOT_RADIUS, cad.CATCH_FOOT_HEIGHT / 2)),
            )
            ET.SubElement(
                booster,
                "geom",
                name=f"bracket_{side}",
                type="box",
                pos=_mm(
                    (
                        0,
                        sign * (cad.SHELL_RADIUS + reach / 2),
                        z + cad.CATCH_FOOT_HEIGHT / 2 + cad.CATCH_BRACKET_HEIGHT / 2,
                    )
                ),
                size=_mm((cad.CATCH_BRACKET_WIDTH / 2, reach / 2, cad.CATCH_BRACKET_HEIGHT / 2)),
            )

    return mujoco.MjSpec.from_string(ET.tostring(root, encoding="unicode"))


def make_quadrotor_spec(*, mass: float = DRONE_MASS, collide: bool = False) -> mujoco.MjSpec:
    """Build an independent MjSpec submodule for the heavy-lift quadrotor body and motors."""
    scale = mass / DRONE_MASS
    root = ET.Element("mujoco", model="towercatch_quadrotor_module")
    ET.SubElement(root, "compiler", angle="radian", autolimits="true")
    if collide:
        default = ET.SubElement(root, "default")
        ET.SubElement(default, "geom", **_CONTACT_DEFAULTS)
    world = ET.SubElement(root, "worldbody")
    drone = ET.SubElement(world, "body", name="drone", pos="0 0 0")
    ET.SubElement(
        drone,
        "inertial",
        pos="0 0 0",
        mass=str(mass),
        diaginertia=_vec(DRONE_INERTIA * scale),
    )
    no_col = {} if collide else dict(contype="0", conaffinity="0")
    ET.SubElement(
        drone,
        "geom",
        name="drone_hub",
        type="box",
        size=".18 .15 .06",
        rgba=".14 .2 .26 1",
        **no_col,
    )
    ET.SubElement(drone, "geom", name="mount", type="cylinder", pos="0 0 -.08", size=".07 .08", **no_col)
    ET.SubElement(drone, "site", name="payload_mount", pos=_vec((0, 0, -DRONE_Z)), size="0.003")

    actuators = ET.SubElement(root, "actuator")
    for idx, ((x, y), drag) in enumerate(zip(HUBS, YAW_LEVERS), 1):
        hub = (x, y, 0.03)
        name = f"rotor_{idx}"
        ET.SubElement(
            drone,
            "geom",
            name=f"boom_{idx}",
            type="capsule",
            fromto="0 0 0 " + _vec(hub),
            size=".027",
            rgba=".2 .3 .4 1",
            **no_col,
        )
        ET.SubElement(
            drone,
            "geom",
            name=f"disk_{idx}",
            type="cylinder",
            pos=_vec(hub),
            size=_vec((DISK_RADIUS, 0.004)),
            rgba=".25 .55 .65 .45",
            contype="0",
            conaffinity="0",
        )
        ET.SubElement(drone, "site", name=name, pos=_vec(hub), size=".01")
        ET.SubElement(
            actuators,
            "motor",
            name=f"motor_{name}",
            site=name,
            gear=_vec((0, 0, 1, 0, 0, drag)),
            ctrlrange=_vec((0, MAX_ROTOR_N)),
        )

    return mujoco.MjSpec.from_string(ET.tostring(root, encoding="unicode"))


def attach_submodule(
    parent: mujoco.MjSpec,
    child: mujoco.MjSpec,
    tag: str,
    site_name: str,
    *,
    prefix: str = "",
) -> None:
    """Attach a child MjSpec onto parent at site_name without <default> conflict warnings."""
    mount = parent.site(site_name)
    if mount is None:
        raise ValueError(f"Mount site {site_name!r} not found in parent spec.")
    if prefix:
        parent.attach(child, prefix=prefix, site=mount)
        return

    tmp_prefix = f"_{tag}_"
    parent.attach(child, prefix=tmp_prefix, site=mount)
    collections = (
        parent.bodies,
        parent.joints,
        parent.geoms,
        parent.sites,
        parent.actuators,
        parent.meshes,
        parent.materials,
        parent.textures,
        parent.sensors,
        parent.cameras,
        parent.lights,
        parent.pairs,
        parent.tendons,
    )
    plen = len(tmp_prefix)
    for collection in collections:
        for item in collection:
            if item.name.startswith(tmp_prefix):
                item.name = item.name[plen:]
    for act in parent.actuators:
        if act.target.startswith(tmp_prefix):
            act.target = act.target[plen:]
    for geom in parent.geoms:
        if geom.meshname.startswith(tmp_prefix):
            geom.meshname = geom.meshname[plen:]
        if geom.material.startswith(tmp_prefix):
            geom.material = geom.material[plen:]


def compose_sim_spec(cfg: SceneAssemblyConfig) -> mujoco.MjSpec:
    """Compose a unified simulation MjSpec from pluggable tower, booster, and quadrotor specs."""
    if not (cfg.with_quadrotor or cfg.with_booster):
        raise ValueError("At least one of with_quadrotor or with_booster must be True.")

    arena = make_arena_spec(
        dt=cfg.dt,
        start_pos=cfg.start_pos,
        ground_collision=cfg.with_tower,
        cone_elliptic=cfg.with_tower,
        model_name=cfg.model_name,
    )
    if cfg.with_tower:
        attach_submodule(arena, make_tower_spec(), "tower", "tower_mount")

    if cfg.with_booster:
        booster = make_booster_spec(mass=cfg.booster_mass, collide=cfg.with_tower)
        booster.body("booster").add_freejoint(name="free")
        attach_submodule(arena, booster, "booster", "craft_spawn")
        if cfg.with_quadrotor:
            quad = make_quadrotor_spec(mass=cfg.drone_mass, collide=cfg.with_tower)
            attach_submodule(arena, quad, "drone", "drone_mount")
    else:
        quad = make_quadrotor_spec(mass=cfg.drone_mass, collide=cfg.with_tower)
        quad.body("drone").add_freejoint(name="free")
        attach_submodule(arena, quad, "drone", "craft_spawn")

    return arena


__all__ = [
    "BOOSTER_INERTIA",
    "BOOSTER_MASS",
    "DISK_RADIUS",
    "DRONE_INERTIA",
    "DRONE_MASS",
    "DRONE_Z",
    "HUBS",
    "MAX_ROTOR_N",
    "SceneAssemblyConfig",
    "YAW_LEVERS",
    "attach_submodule",
    "compose_sim_spec",
    "make_arena_spec",
    "make_booster_spec",
    "make_quadrotor_spec",
    "make_tower_spec",
]
