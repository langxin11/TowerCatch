"""Modular MuJoCo MjSpec submodules for arena, catch tower, booster, and quadrotor."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path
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
_VISUAL_GEOM = dict(contype="0", conaffinity="0", mass="0", group="2")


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
    rail_compliance: bool = False
    rail_stroke_m: float = 0.025
    rail_stiffness_Npm: float = 12000.0
    rail_damping_Nsm: float = 440.0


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
    ET.SubElement(root, "statistic", center="0.65 0 2.0", extent="4.2")
    visual = ET.SubElement(root, "visual")
    ET.SubElement(visual, "global", offwidth="1920", offheight="1080", azimuth="132", elevation="-14")
    ET.SubElement(visual, "quality", shadowsize="4096", offsamples="4")
    ET.SubElement(visual, "map", shadowclip="1.8", shadowscale="1", znear="0.005", zfar="50", haze="0.22")
    ET.SubElement(
        visual, "headlight", active="1", ambient="0.28 0.30 0.34",
        diffuse="0.24 0.24 0.26", specular="0.10 0.10 0.12",
    )
    ET.SubElement(visual, "rgba", haze="0.82 0.88 0.92 1")
    opt_attrs = dict(timestep=str(dt), gravity="0 0 -9.81", integrator="implicitfast")
    if cone_elliptic:
        opt_attrs.update(cone="elliptic", iterations="80")
    ET.SubElement(root, "option", **opt_attrs)
    if ground_collision:
        default = ET.SubElement(root, "default")
        ET.SubElement(default, "geom", **_CONTACT_DEFAULTS)
    assets = ET.SubElement(root, "asset")
    ET.SubElement(
        assets, "texture", name="skybox", type="skybox", builtin="gradient",
        rgb1="0.36 0.56 0.75", rgb2="0.86 0.91 0.95", width="512", height="3072",
    )
    ET.SubElement(
        assets, "texture", name="apron_tex", type="2d", builtin="checker",
        rgb1="0.54 0.56 0.57", rgb2="0.49 0.51 0.52", mark="edge", markrgb="0.41 0.43 0.45",
        width="512", height="512",
    )
    ET.SubElement(
        assets, "material", name="arena_apron", texture="apron_tex", texrepeat="0.8 0.8", texuniform="true",
        metallic="0.0", roughness="0.86", specular="0.06", shininess="0.08", reflectance="0.02",
    )
    ET.SubElement(
        assets, "material", name="arena_plinth_steel", rgba="0.18 0.21 0.24 1",
        metallic="0.65", roughness="0.38", specular="0.35", shininess="0.45",
    )
    ET.SubElement(
        assets, "material", name="arena_pad_ring", rgba="0.82 0.44 0.08 1",
        metallic="0.25", roughness="0.45", specular="0.30", shininess="0.40",
    )
    ET.SubElement(
        assets, "material", name="arena_pad_core", rgba="0.24 0.27 0.30 1",
        metallic="0.20", roughness="0.68", specular="0.18", shininess="0.25",
    )
    world = ET.SubElement(root, "worldbody")
    ET.SubElement(
        world, "light", name="sun_key", pos="2.5 -4.0 7.5", dir="-0.36 0.52 -0.77",
        directional="true", castshadow="true", diffuse="0.80 0.76 0.70", specular="0.28 0.26 0.24",
    )
    ET.SubElement(
        world, "light", name="sky_fill", pos="-3.0 3.0 5.5", dir="0.42 -0.46 -0.78",
        directional="true", castshadow="false", diffuse="0.30 0.36 0.44", specular="0.12 0.14 0.18",
    )
    ET.SubElement(world, "camera", name="overview", pos="4.2 -4.1 3.35", xyaxes="0.69 0.72 0 -0.24 0.23 0.94")
    ET.SubElement(
        world, "camera", name="catch_close", pos="2.15 -1.15 3.02", xyaxes="0.78 0.62 0 -0.14 0.18 0.97",
    )
    ground_attrs = dict(name="ground", type="plane", size="0 0 0.05", material="arena_apron")
    if not ground_collision:
        ground_attrs.update(contype="0", conaffinity="0")
    ET.SubElement(world, "geom", **ground_attrs)
    if ground_collision:
        ET.SubElement(
            world, "geom", name="tower_plinth_vis", type="box", pos="0 0 0.004", size="0.52 0.52 0.004",
            material="arena_plinth_steel", **_VISUAL_GEOM,
        )
        ET.SubElement(
            world, "geom", name="catch_pad_ring_vis", type="cylinder", pos="1.26 0 0.001", size="0.46 0.001",
            material="arena_pad_ring", **_VISUAL_GEOM,
        )
        ET.SubElement(
            world, "geom", name="catch_pad_core_vis", type="cylinder", pos="1.26 0 0.002", size="0.43 0.0015",
            material="arena_pad_core", **_VISUAL_GEOM,
        )
    ET.SubElement(world, "site", name="tower_mount", pos="0 0 0", size="0.003")
    ET.SubElement(world, "site", name="craft_spawn", pos=_vec(start_pos), size="0.003")
    return mujoco.MjSpec.from_string(ET.tostring(root, encoding="unicode"))


def make_tower_spec(
    *,
    rail_compliance: bool = False,
    rail_stroke_m: float = 0.025,
    rail_stiffness_Npm: float = 12000.0,
    rail_damping_Nsm: float = 440.0,
) -> mujoco.MjSpec:
    """Build an independent MjSpec submodule for the dual catch arms, rails, and buffers."""
    from .rail import geometry as cad

    root = ET.Element("mujoco", model="towercatch_tower_module")
    ET.SubElement(root, "compiler", angle="radian", autolimits="true")
    default = ET.SubElement(root, "default")
    ET.SubElement(default, "geom", **_CONTACT_DEFAULTS)
    assets = ET.SubElement(root, "asset")
    ET.SubElement(
        assets, "material", name="tower_rail_steel", rgba="0.62 0.67 0.71 1",
        metallic="0.75", roughness="0.30", specular="0.50", shininess="0.55",
    )
    ET.SubElement(
        assets, "material", name="tower_ramp_ochre", rgba="0.86 0.46 0.08 1",
        metallic="0.32", roughness="0.40", specular="0.35", shininess="0.45",
    )
    ET.SubElement(
        assets, "material", name="tower_buffer_pad", rgba="0.14 0.17 0.20 1",
        metallic="0.08", roughness="0.78", specular="0.12", shininess="0.15",
    )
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
        ET.SubElement(
            arm, "inertial", pos=".72 0 0", mass="4.4" if rail_compliance else "5",
            diaginertia=".012 .88 .88",
        )
        ET.SubElement(actuators, "motor", name=f"motor_{side}", joint=f"hinge_{side}", ctrlrange="-120 120")
        rail = arm
        if rail_compliance:
            rail = ET.SubElement(arm, "body", name=f"rail_carriage_{side}", pos="0 0 0")
            ET.SubElement(
                rail, "inertial", pos=_mm((middle, 0, top - 6)), mass=".6", diaginertia=".008 .018 .012",
            )
            ET.SubElement(
                rail, "joint", name=f"rail_slide_{side}", type="slide", axis="0 0 1",
                limited="true", range=_vec((-rail_stroke_m, 0)), stiffness=str(rail_stiffness_Npm),
                damping=str(rail_damping_Nsm), springref="0", armature=".02",
            )
        ET.SubElement(
            rail,
            "site",
            name=f"rail_frame_{side}",
            pos=_mm((middle, 0, top)),
            xyaxes=f"1 0 0 0 0 {sign}",
            size="0.003",
        )
        ET.SubElement(
            rail,
            "geom",
            name=f"seat_{side}",
            type="box",
            pos=_mm((middle, 0, top - 6)),
            size=_mm((half, cad.RAIL_HALF_WIDTH, 6)),
            material="tower_rail_steel",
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
            ET.SubElement(rail, "geom", name=name, type="mesh", mesh=name, material="tower_ramp_ochre")

        vertices = []
        for x in (middle - 250, middle + 250):
            for z in np.linspace(-32.5, 32.5, 17):
                y = center - np.sqrt(radius**2 - z**2)
                vertices.append((x, sign * y, z))
            vertices.extend([(x, sign * (-35), -32.5), (x, sign * (-35), 32.5)])
        buf_name = f"buffer_{side}"
        ET.SubElement(assets, "mesh", name=buf_name, vertex=_mm(np.ravel(vertices)))
        ET.SubElement(arm, "geom", name=buf_name, type="mesh", mesh=buf_name, material="tower_buffer_pad")

    return mujoco.MjSpec.from_string(ET.tostring(root, encoding="unicode"))


def make_booster_spec(*, mass: float = BOOSTER_MASS, collide: bool = True) -> mujoco.MjSpec:
    """Build an independent MjSpec submodule for the first-stage booster and catch feet."""
    from .rail import geometry as cad

    scale = mass / BOOSTER_MASS
    root = ET.Element("mujoco", model="towercatch_booster_module")
    ET.SubElement(root, "compiler", angle="radian", autolimits="true")
    assets = ET.SubElement(root, "asset")
    ET.SubElement(
        assets, "material", name="booster_stainless", rgba="0.76 0.80 0.83 1",
        metallic="0.80", roughness="0.28", specular="0.60", shininess="0.65",
    )
    ET.SubElement(
        assets, "material", name="booster_hardware", rgba="0.80 0.42 0.08 1",
        metallic="0.35", roughness="0.38", specular="0.35", shininess="0.45",
    )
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
        material="booster_stainless",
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
                material="booster_hardware",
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
                material="booster_hardware",
            )

    return mujoco.MjSpec.from_string(ET.tostring(root, encoding="unicode"))


def make_quadrotor_spec(*, mass: float = DRONE_MASS, collide: bool = False) -> mujoco.MjSpec:
    """Build an independent MjSpec submodule for the heavy-lift quadrotor body and motors."""
    scale = mass / DRONE_MASS
    root = ET.Element("mujoco", model="towercatch_quadrotor_module")
    ET.SubElement(root, "compiler", angle="radian", autolimits="true")
    assets = ET.SubElement(root, "asset")
    ET.SubElement(
        assets, "material", name="drone_graphite", rgba="0.13 0.18 0.21 1",
        metallic="0.42", roughness="0.38", specular="0.35", shininess="0.45",
    )
    ET.SubElement(
        assets, "material", name="drone_steel", rgba="0.48 0.53 0.56 1",
        metallic="0.78", roughness="0.28", specular="0.55", shininess="0.60",
    )
    ET.SubElement(
        assets, "material", name="drone_ochre", rgba="0.90 0.46 0.08 1",
        metallic="0.32", roughness="0.36", specular="0.35", shininess="0.45",
    )
    ET.SubElement(
        assets, "material", name="drone_blade", rgba="0.10 0.13 0.15 1",
        metallic="0.22", roughness="0.44", specular="0.25", shininess="0.35",
    )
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
        group="3",
        **no_col,
    )
    ET.SubElement(
        drone, "geom", name="mount", type="cylinder", pos="0 0 -.08", size=".07 .08", group="3", **no_col,
    )
    ET.SubElement(drone, "site", name="payload_mount", pos=_vec((0, 0, -DRONE_Z)), size="0.003")
    ET.SubElement(
        drone, "geom", name="drone_hub_vis", type="box", size=".18 .15 .06",
        material="drone_graphite", **_VISUAL_GEOM,
    )
    ET.SubElement(
        drone, "geom", name="drone_deck_vis", type="box", pos="0 0 .06", size=".169 .140 .007",
        material="drone_ochre", **_VISUAL_GEOM,
    )
    ET.SubElement(
        drone, "geom", name="drone_cap_vis", type="box", pos="0 0 .085", size=".117 .090 .022",
        material="drone_graphite", **_VISUAL_GEOM,
    )
    ET.SubElement(
        drone, "geom", name="drone_collar_vis", type="cylinder", pos="0 0 -.068", size=".055 .014",
        material="drone_graphite", **_VISUAL_GEOM,
    )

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
            group="3",
            **no_col,
        )
        ET.SubElement(
            drone,
            "geom",
            name=f"disk_{idx}",
            type="cylinder",
            pos=_vec(hub),
            size=_vec((DISK_RADIUS, 0.004)),
            rgba=".22 .52 .64 .20",
            **_VISUAL_GEOM,
        )
        ET.SubElement(
            drone, "geom", name=f"boom_vis_{idx}", type="capsule", fromto="0 0 0 " + _vec(hub),
            size=".027", material="drone_graphite", **_VISUAL_GEOM,
        )
        ET.SubElement(
            drone, "geom", name=f"strut_vis_{idx}", type="capsule",
            fromto=_vec((0.23 * x, 0.23 * y, -0.038, 0.92 * x, 0.92 * y, 0.024)),
            size=".010", material="drone_steel", **_VISUAL_GEOM,
        )
        ET.SubElement(
            drone, "geom", name=f"motor_can_{idx}", type="cylinder", pos=_vec((x, y, 0.004)),
            size=".046 .024", material="drone_graphite", **_VISUAL_GEOM,
        )
        ET.SubElement(
            drone, "geom", name=f"motor_ring_{idx}", type="cylinder", pos=_vec((x, y, 0.024)),
            size=".047 .006", material="drone_ochre", **_VISUAL_GEOM,
        )
        ET.SubElement(
            drone, "geom", name=f"spinner_{idx}", type="cylinder", pos=_vec((x, y, 0.033)),
            size=".016 .007", material="drone_steel", **_VISUAL_GEOM,
        )
        yaw = np.deg2rad((idx - 1) * 35 + 22)
        for half, sign in enumerate((-1, 1), 1):
            dx, dy = sign * np.cos(yaw), sign * np.sin(yaw)
            ET.SubElement(
                drone, "geom", name=f"blade_{idx}_{half}", type="ellipsoid",
                pos=_vec((x + 0.118 * dx, y + 0.118 * dy, hub[2])), euler=_vec((0, 0, yaw)),
                size=".107 .022 .0055", material="drone_blade", **_VISUAL_GEOM,
            )
            ET.SubElement(
                drone, "geom", name=f"blade_tip_{idx}_{half}", type="ellipsoid",
                pos=_vec((x + 0.215 * dx, y + 0.215 * dy, hub[2])), euler=_vec((0, 0, yaw)),
                size=".024 .013 .004", material="drone_ochre", **_VISUAL_GEOM,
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
        tower = make_tower_spec(
            rail_compliance=cfg.rail_compliance,
            rail_stroke_m=cfg.rail_stroke_m,
            rail_stiffness_Npm=cfg.rail_stiffness_Npm,
            rail_damping_Nsm=cfg.rail_damping_Nsm,
        )
        attach_submodule(arena, tower, "tower", "tower_mount")

    if cfg.with_booster:
        booster = make_booster_spec(mass=cfg.booster_mass, collide=cfg.with_tower)
        payload = booster.body("booster")
        payload.add_freejoint(name="free")
        if cfg.with_quadrotor:
            visual_geom = dict(contype=0, conaffinity=0, mass=0, group=2)
            payload.add_geom(
                name="adapter_flange_vis", type=mujoco.mjtGeom.mjGEOM_CYLINDER, pos=(0, 0, 1.008),
                size=(0.11, 0.014, 0), material="booster_hardware", **visual_geom,
            )
            for idx, (sx, sy) in enumerate(np.sign(HUBS), 1):
                payload.add_geom(
                    name=f"adapter_strut_vis_{idx}", type=mujoco.mjtGeom.mjGEOM_CAPSULE,
                    fromto=(0.07 * sx, 0.07 * sy, 1.0, 0.17 * sx, 0.135 * sy, DRONE_Z),
                    size=(0.012, 0, 0), material="booster_stainless", **visual_geom,
                )
        attach_submodule(arena, booster, "booster", "craft_spawn")
        if cfg.with_quadrotor:
            quad = make_quadrotor_spec(mass=cfg.drone_mass, collide=cfg.with_tower)
            attach_submodule(arena, quad, "drone", "drone_mount")
    else:
        quad = make_quadrotor_spec(mass=cfg.drone_mass, collide=cfg.with_tower)
        quad.body("drone").add_freejoint(name="free")
        attach_submodule(arena, quad, "drone", "craft_spawn")

    return arena


def enrich_scene_xml(
    xml_str: str,
    *,
    xml_dir: Path,
    glb_path: Path | None = None,
    keyframes: Sequence[tuple[str, Sequence[float]]] = (),
    include_cad_meshes: bool = True,
) -> str:
    """Add file-backed apron and CAD visuals to a serialized modular scene."""
    from .rail.meshes import export_demo_meshes, write_concrete_apron_png

    root = ET.fromstring(xml_str)
    assets = root.find("asset")
    apron = assets.find("texture[@name='apron_tex']")
    mesh_dir = Path(xml_dir) / "meshes"
    write_concrete_apron_png(mesh_dir / "concrete_apron.png")
    apron.attrib = dict(name="apron_tex", type="2d", file="meshes/concrete_apron.png")

    glb = (
        Path(glb_path) if glb_path is not None
        else Path(__file__).resolve().parents[2] / "cad" / "exports" / "TowerCatch_parallel.glb"
    )
    if include_cad_meshes and glb.is_file():
        world = root.find("worldbody")
        compliant = world.find(".//body[@name='rail_carriage_left']") is not None
        targets = {
            "tower": world,
            "carriage": world,
            "left": world.find(".//body[@name='arm_left']"),
            "right": world.find(".//body[@name='arm_right']"),
            "rail_left": world.find(".//body[@name='rail_carriage_left']"),
            "rail_right": world.find(".//body[@name='rail_carriage_right']"),
            "rocket": world.find(".//body[@name='booster']"),
        }
        for i, mesh in enumerate(export_demo_meshes(glb, mesh_dir, split_rail_carriages=compliant)):
            target = targets[mesh["body"]]
            if target is None:
                continue
            name, material = f"cad_vis_{i}", f"cad_mat_{i}"
            ET.SubElement(
                assets, "mesh", name=name, file=f"meshes/{Path(mesh['file']).name}",
                inertia="shell", maxhullvert="4",
            )
            rgb = mesh["rgb"]
            darkest, brightest = min(rgb), max(rgb)
            chroma = brightest - darkest
            if chroma > 0.22 and rgb[0] > rgb[2]:
                finish = (0.32, 0.38, 0.40, 0.50)
            elif darkest > 0.52 and chroma < 0.12:
                finish = (0.82, 0.27, 0.65, 0.70)
            elif brightest < 0.26:
                finish = (0.46, 0.50, 0.28, 0.35)
            else:
                finish = (0.40, 0.45, 0.35, 0.45)
            properties = dict(zip(("metallic", "roughness", "specular", "shininess"), map(str, finish)))
            ET.SubElement(assets, "material", name=material, rgba=_vec((*rgb, 1)), **properties)
            ET.SubElement(
                target, "geom", name=f"cad_geom_{i}", type="mesh", mesh=name,
                material=material, **_VISUAL_GEOM,
            )

        proxy_names = {"shell"}
        for side in ("left", "right"):
            proxy_names.update(
                f"{part}_{side}" for part in ("seat", "ramp_entry", "ramp_exit", "buffer", "foot", "bracket")
            )
        for geom in world.iter("geom"):
            if geom.get("name") in proxy_names:
                geom.set("group", "3")

    if keyframes:
        keys = root.find("keyframe")
        if keys is None:
            keys = ET.SubElement(root, "keyframe")
        for name, qpos in keyframes:
            ET.SubElement(keys, "key", name=name, qpos=_vec(qpos))

    ET.indent(root, space="  ")
    return ET.tostring(root, encoding="unicode")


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
    "enrich_scene_xml",
    "make_arena_spec",
    "make_booster_spec",
    "make_quadrotor_spec",
    "make_tower_spec",
]
