"""Shared rigid-assembly quadrotor dynamics, mixer, and MuJoCo plant helpers."""

from __future__ import annotations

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
ROTOR_DRAG_COEFF = 0.18  # 1/s, isotropic planar linear rotor drag (Faessler et al. 2018)
# Rows map rotor thrust to collective force, roll, pitch, and yaw moment.
MIXER = np.vstack((np.ones(4), HUBS[:, 1], -HUBS[:, 0], YAW_LEVERS))
MIXER_INV = np.linalg.inv(MIXER)


def _vec(values) -> str:
    return " ".join(f"{v:.10g}" for v in values)


def _elem(parent: ET.Element, tag: str, **attrs: str) -> ET.Element:
    return ET.SubElement(parent, tag, attrs)


def attach_quadrotor(
    booster: ET.Element,
    actuator: ET.Element,
    drone_mass: float = DRONE_MASS,
) -> ET.Element:
    """Attach the 4-rotor quadrotor body, rotor sites, and motors atop a booster body."""
    drone = _elem(booster, "body", name="drone", pos=_vec((0, 0, DRONE_Z)))
    _elem(drone, "inertial", pos="0 0 0", mass=str(drone_mass), diaginertia=_vec(DRONE_INERTIA))
    _elem(drone, "geom", name="drone_hub", type="box", size=".18 .15 .06", rgba=".14 .2 .26 1")
    _elem(drone, "geom", name="mount", type="cylinder", pos="0 0 -.08", size=".07 .08")
    for idx, ((x, y), drag) in enumerate(zip(HUBS, YAW_LEVERS), 1):
        hub = (x, y, 0.03)
        name = f"rotor_{idx}"
        _elem(
            drone,
            "geom",
            name=f"boom_{idx}",
            type="capsule",
            fromto="0 0 0 " + _vec(hub),
            size=".027",
            rgba=".2 .3 .4 1",
        )
        _elem(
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
        _elem(drone, "site", name=name, pos=_vec(hub), size=".01")
        _elem(
            actuator,
            "motor",
            name=f"motor_{name}",
            site=name,
            gear=_vec((0, 0, 1, 0, 0, drag)),
            ctrlrange=_vec((0, MAX_ROTOR_N)),
        )
    return drone


def make_free_flight_model(
    dt: float = 0.001,
    booster_mass: float = BOOSTER_MASS,
    start_pos: tuple[float, float, float] | np.ndarray = (0.0, 0.0, 2.5),
) -> str:
    """Build an obstacle-free MuJoCo XML for decoupled quadrotor flight benchmarking."""
    scale = booster_mass / BOOSTER_MASS
    root = ET.Element("mujoco", model="Free-flight quadrotor booster")
    _elem(root, "compiler", angle="radian", autolimits="true")
    _elem(root, "option", timestep=str(dt), gravity="0 0 -9.81", integrator="implicitfast")
    world = _elem(root, "worldbody")
    _elem(world, "geom", name="ground", type="plane", size="5 5 .1", contype="0", conaffinity="0")
    booster = _elem(world, "body", name="booster", pos=_vec(start_pos))
    _elem(booster, "freejoint", name="free")
    _elem(
        booster,
        "inertial",
        pos="0 0 0",
        mass=str(booster_mass),
        diaginertia=_vec(BOOSTER_INERTIA * scale),
    )
    _elem(booster, "geom", name="shell", type="cylinder", size="0.125 0.75", contype="0", conaffinity="0")
    actuator = _elem(root, "actuator")
    attach_quadrotor(booster, actuator)
    ET.indent(root)
    return ET.tostring(root, encoding="unicode")


def booster_dof_adr(model: mujoco.MjModel, booster: int) -> int:
    """Return the starting index in qvel/qacc for the booster's 6-DOF freejoint."""
    return int(model.jnt_dofadr[model.body_jntadr[booster]])


def nominal_composite_inertia(
    booster_mass: float = BOOSTER_MASS,
    drone_mass: float = DRONE_MASS,
) -> np.ndarray:
    """Compute nominal principal inertia [J_xx, J_yy, J_zz] via the parallel-axis theorem."""
    scale = booster_mass / BOOSTER_MASS
    i_b = BOOSTER_INERTIA * scale
    mass_tot = booster_mass + drone_mass
    offset_z = DRONE_Z * drone_mass / mass_tot
    d_b = -offset_z
    d_d = DRONE_Z - offset_z
    return np.array(
        [
            i_b[0] + booster_mass * d_b**2 + DRONE_INERTIA[0] + drone_mass * d_d**2,
            i_b[1] + booster_mass * d_b**2 + DRONE_INERTIA[1] + drone_mass * d_d**2,
            i_b[2] + DRONE_INERTIA[2],
        ]
    )


def composite_inertia(model: mujoco.MjModel, booster: int, drone: int) -> np.ndarray:
    """Compute principal inertia [J_xx, J_yy, J_zz] about the composite CoM from MjModel."""
    mass_b = float(model.body_mass[booster])
    mass_d = float(model.body_mass[drone])
    mass_tot = mass_b + mass_d
    offset_z = DRONE_Z * mass_d / mass_tot
    d_b = -offset_z
    d_d = DRONE_Z - offset_z
    i_b = model.body_inertia[booster]
    i_d = model.body_inertia[drone]
    return np.array(
        [
            i_b[0] + mass_b * d_b**2 + i_d[0] + mass_d * d_d**2,
            i_b[1] + mass_b * d_b**2 + i_d[1] + mass_d * d_d**2,
            i_b[2] + i_d[2],
        ]
    )


def apply_rotor_drag(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    booster: int,
    mass: float,
    com_velocity: np.ndarray,
    drag_coeff: float = ROTOR_DRAG_COEFF,
    extra_force: np.ndarray | None = None,
    extra_torque: np.ndarray | None = None,
) -> np.ndarray:
    """Apply planar linear rotor drag (plus optional disturbance wrench) at the composite CoM."""
    b3 = data.xmat[booster].reshape(3, 3)[:, 2]
    drag = -mass * drag_coeff * (com_velocity - float(np.dot(b3, com_velocity)) * b3)
    total_force = drag if extra_force is None else drag + extra_force
    torque = np.zeros(3) if extra_torque is None else extra_torque
    data.qfrc_applied[:] = 0.0
    mujoco.mj_applyFT(
        model,
        data,
        total_force,
        torque,
        data.subtree_com[booster],
        booster,
        data.qfrc_applied,
    )
    return drag
