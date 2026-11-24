"""不依赖 MuJoCo 的 MJCF 解析：提取 preflight 与测试需要的几何/质量/驱动参数。

只支持本仓库最小模型的结构（见 simulation/mjcf/towercatch_minimal.xml）。
结构变了会给出明确报错，而不是静默给出错误结论。
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

LEFT, RIGHT = +1, -1

# MJCF 里的对象名（plant 与 preflight 共用，改名时只需改这里）
ARM_BODIES = {LEFT: "arm_left_root", RIGHT: "arm_right_root"}
ARM_JOINTS = {LEFT: "arm_left_hinge", RIGHT: "arm_right_hinge"}
PAD_GEOMS = {LEFT: "pad_left_collision", RIGHT: "pad_right_collision"}
MOTORS = {LEFT: "motor_left", RIGHT: "motor_right"}
ROCKET_BODY = "rocket"
ROCKET_GEOM = "rocket_cylinder"
GROUND_GEOM = "ground"

# MuJoCo 默认值（MJCF 未写时使用）
_DEFAULT_FRICTION = (1.0, 0.005, 0.0001)
_DEFAULT_SOLREF = (0.02, 1.0)


class MjcfError(ValueError):
    """MJCF 结构与预期不符。"""


def _floats(text: str | None, n: int | None = None, default=None) -> tuple[float, ...]:
    if text is None:
        if default is None:
            raise MjcfError("缺少必需的数值属性")
        return tuple(default)
    vals = tuple(float(x) for x in text.split())
    if n is not None and len(vals) != n:
        raise MjcfError(f"期望 {n} 个数，得到 {len(vals)}: {text!r}")
    return vals


@dataclass(frozen=True)
class ArmInfo:
    side: int  # +1 左臂（+y 侧），-1 右臂
    root: tuple[float, float, float]
    axis_z: float  # 关节轴 z 分量（+1 / -1）；世界系转角 = axis_z * q
    q_range: tuple[float, float]
    pad_pos: tuple[float, float, float]  # 臂坐标系下 pad 中心
    pad_half: tuple[float, float, float]  # pad 半尺寸 (沿臂长, 厚度, 高)
    ctrl_range: tuple[float, float] | None
    beam_length: float
    hinge_inertia_kgm2: float
    hinge_damping_Nms: float


@dataclass(frozen=True)
class MjcfInfo:
    path: Path
    timestep: float
    gravity: float  # 重力加速度大小 (m/s^2)
    geom_friction: tuple[float, float, float]
    geom_solref: tuple[float, float]
    arms: dict[int, ArmInfo]
    rocket_pos: tuple[float, float, float]
    rocket_mass: float
    rocket_inertia: tuple[float, float, float]
    rocket_radius: float
    rocket_half_height: float
    ground_z: float
    keyframes: dict[str, tuple[float, ...]]

    @property
    def rocket_weight(self) -> float:
        return self.rocket_mass * self.gravity

    @property
    def rocket_bottom_z(self) -> float:
        return self.rocket_pos[2] - self.rocket_half_height


def _find(root: ET.Element, xpath: str, what: str) -> ET.Element:
    el = root.find(xpath)
    if el is None:
        raise MjcfError(f"MJCF 中找不到 {what}（xpath: {xpath}）")
    return el


def parse_mjcf(path: str | Path) -> MjcfInfo:
    path = Path(path)
    root = ET.parse(path).getroot()

    compiler = root.find("compiler")
    angle = compiler.get("angle", "degree") if compiler is not None else "degree"
    to_rad = 1.0 if angle == "radian" else math.pi / 180.0

    option = root.find("option")
    timestep = float(option.get("timestep", "0.002")) if option is not None else 0.002
    gravity_vec = _floats(option.get("gravity") if option is not None else None,
                          3, default=(0.0, 0.0, -9.81))
    gravity = math.sqrt(sum(g * g for g in gravity_vec))

    dgeom = root.find("default/geom")
    djoint = root.find("default/joint")
    friction = _floats(dgeom.get("friction") if dgeom is not None else None, 3,
                       default=_DEFAULT_FRICTION)
    solref = _floats(dgeom.get("solref") if dgeom is not None else None, 2,
                     default=_DEFAULT_SOLREF)

    arms: dict[int, ArmInfo] = {}
    for side, body_name in ARM_BODIES.items():
        body = _find(root, f".//body[@name='{body_name}']", f"body {body_name}")
        joint = _find(body, f"joint[@name='{ARM_JOINTS[side]}']", f"joint {ARM_JOINTS[side]}")
        axis = _floats(joint.get("axis"), 3)
        if abs(axis[0]) > 1e-9 or abs(axis[1]) > 1e-9 or abs(abs(axis[2]) - 1.0) > 1e-9:
            raise MjcfError(f"{ARM_JOINTS[side]} 的轴必须是 ±Z（竖直），得到 {axis}")
        rng = _floats(joint.get("range"), 2)
        pad = _find(body, f"geom[@name='{PAD_GEOMS[side]}']", f"geom {PAD_GEOMS[side]}")
        beam = body.find("geom[@type='capsule']")
        beam_length = 0.0
        if beam is not None and beam.get("fromto"):
            ft = _floats(beam.get("fromto"), 6)
            beam_length = math.dist(ft[:3], ft[3:])
        # The supported bench layout has a horizontal capsule beam and box pad.
        # Include the capsule end caps, parallel-axis terms and motor armature so
        # the toy plant scales with the model instead of assuming a full-size arm.
        inertia = 3.75  # Legacy fallback for MJCFs without explicit geom masses.
        if beam_length > 0 and beam.get("mass") is not None and pad.get("mass") is not None:
            mass = float(beam.get("mass"))
            radius = _floats(beam.get("size"))[0]
            cylinder_mass = mass * beam_length / (beam_length + 4.0 * radius / 3.0)
            caps_mass = mass - cylinder_mass
            inertia = cylinder_mass * (beam_length**2 / 12.0 + radius**2 / 4.0)
            inertia += caps_mass * (
                2.0 * radius**2 / 5.0 + 3.0 * beam_length * radius / 8.0 + beam_length**2 / 4.0)
            inertia += mass * sum(((ft[i] + ft[i + 3]) / 2.0)**2 for i in (0, 1))
            pad_pos, pad_half = _floats(pad.get("pos"), 3), _floats(pad.get("size"), 3)
            inertia += float(pad.get("mass")) * sum(
                pad_pos[i]**2 + pad_half[i]**2 / 3.0 for i in (0, 1))
            default_armature = djoint.get("armature", "0") if djoint is not None else "0"
            inertia += float(joint.get("armature", default_armature))
        damping = float(joint.get("damping", djoint.get("damping", "0") if djoint is not None else "0"))
        motor = root.find(f".//actuator/motor[@joint='{ARM_JOINTS[side]}']")
        ctrl_range = None
        if motor is not None and motor.get("ctrlrange"):
            r = _floats(motor.get("ctrlrange"), 2)
            ctrl_range = (r[0], r[1])
        arms[side] = ArmInfo(
            side=side,
            root=_floats(body.get("pos"), 3),
            axis_z=math.copysign(1.0, axis[2]),
            q_range=(rng[0] * to_rad, rng[1] * to_rad),
            pad_pos=_floats(pad.get("pos"), 3),
            pad_half=_floats(pad.get("size"), 3),
            ctrl_range=ctrl_range,
            beam_length=beam_length,
            hinge_inertia_kgm2=inertia,
            hinge_damping_Nms=damping,
        )

    rocket = _find(root, f".//body[@name='{ROCKET_BODY}']", f"body {ROCKET_BODY}")
    inertial = _find(rocket, "inertial", "rocket 的 <inertial>")
    cyl = _find(rocket, f"geom[@name='{ROCKET_GEOM}']", f"geom {ROCKET_GEOM}")
    if cyl.get("type") != "cylinder":
        raise MjcfError("rocket_cylinder 必须是 cylinder")
    radius, half_h = _floats(cyl.get("size"), 2)

    ground = _find(root, f".//geom[@name='{GROUND_GEOM}']", f"geom {GROUND_GEOM}")
    ground_z = _floats(ground.get("pos"), 3, default=(0.0, 0.0, 0.0))[2]

    keyframes = {}
    for key in root.findall(".//keyframe/key"):
        keyframes[key.get("name", "")] = _floats(key.get("qpos"))

    return MjcfInfo(
        path=path,
        timestep=timestep,
        gravity=gravity,
        geom_friction=(friction[0], friction[1], friction[2]),
        geom_solref=(solref[0], solref[1]),
        arms=arms,
        rocket_pos=_floats(rocket.get("pos"), 3),
        rocket_mass=float(inertial.get("mass")),
        rocket_inertia=_floats(inertial.get("diaginertia"), 3),
        rocket_radius=radius,
        rocket_half_height=half_h,
        ground_z=ground_z,
        keyframes=keyframes,
    )
