"""Two-camera MuJoCo + CAD GLB presentation video recording."""

from __future__ import annotations

from functools import lru_cache
from io import BytesIO
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import pandas as pd
from PIL import Image, ImageDraw, ImageFont, ImageOps

from .meshes import export_demo_meshes

WIDTH, HEIGHT, FPS = 1920, 1080, 30
SPEED = 0.5
INK, MUTE, TEAL, PAPER = "#182F3A", "#506771", "#007D78", "#F5F5F0"
REFERENCE = "#BF712B"

HOIST_PHASES = {
    "approach": "助推器接近",
    "closing": "双臂向内闭合",
    "descent": "捕获脚下降",
    "seating": "捕获脚落座",
    "transfer": "吊绳逐步卸载",
    "hold": "双轨承载保持",
}

DRONE_PHASES = {
    "approach": "从塔外飞近",
    "hover": "捕获区上方悬停",
    "closing": "双臂闭合",
    "descent": "对准后竖直缓降",
    "seating": "捕获脚落座",
    "transfer": "旋翼卸载",
    "hold": "双轨承载",
}

# Both lights, the sky, and pavement belong only to the presentation scene.
PRESENTATION_SCENE = f"""
<mujoco model="CAD catch replay">
  <compiler angle="radian"/>
  <statistic center="0.42 0 1.85" extent="3.7"/>
  <visual>
    <global offwidth="{WIDTH}" offheight="{HEIGHT}"/>
    <quality shadowsize="8192" offsamples="4"/>
    <map shadowclip="1.35" shadowscale="1" znear="0.002" zfar="30" haze="0.2"/>
    <headlight active="1" ambient="0.40 0.42 0.46" diffuse="0.36 0.36 0.38" specular="0.16 0.16 0.16"/>
    <rgba haze="0.79 0.87 0.90 1"/>
  </visual>
  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.51 0.69 0.80" rgb2="0.85 0.90 0.92"
             width="512" height="3072"/>
    <texture name="pavement" type="2d" file="concrete.png"/>
    <material name="concrete" texture="pavement" texrepeat="0.8 0.8" texuniform="true"
              specular="0.03" shininess="0.03"/>
  </asset>
  <worldbody>
    <light pos="1 -3 6" dir="-0.38 0.54 -0.75" directional="true" castshadow="true"
           diffuse="0.64 0.60 0.53" specular="0.18 0.17 0.16" ambient="0.07 0.07 0.07"/>
    <light pos="-2 2 4" dir="0.4 -0.5 -0.77" directional="true" castshadow="false"
           diffuse="0.22 0.25 0.32" specular="0.12 0.14 0.16"/>
    <geom type="plane" size="0 0 0.01" material="concrete" contype="0" conaffinity="0"/>
  </worldbody>
</mujoco>
"""


def _ensure_ffmpeg() -> None:
    if shutil.which("ffmpeg") is None:
        raise RuntimeError("FFmpeg is required on PATH.")


def _ffmpeg_command(output: Path) -> list[str]:
    return [
        "ffmpeg",
        "-hide_banner",
        "-loglevel",
        "error",
        "-y",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        f"{WIDTH}x{HEIGHT}",
        "-r",
        str(FPS),
        "-i",
        "-",
        "-an",
        "-c:v",
        "libx264",
        "-crf",
        "17",
        "-preset",
        "fast",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(output),
    ]


def cjk_font(requested: str | None) -> str:
    candidates = [
        requested,
        "C:/Windows/Fonts/msyh.ttc",
        "/System/Library/Fonts/PingFang.ttc",
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    ]
    for path in candidates:
        if path and Path(path).is_file():
            return str(path)
    raise RuntimeError("Please specify a Chinese font using --font.")


def concrete_texture() -> bytes:
    """Tileable aggregate and fine expansion joints on a pale concrete apron."""
    rng = np.random.default_rng(37)
    n = 512
    grain = rng.normal(0, 2.0, (n, n))
    base = np.array([161, 164, 163]) + grain[:, :, None]
    base[:2, :, :] -= 13
    base[:, :2, :] -= 13
    bitmap = Image.fromarray(np.uint8(np.clip(base, 0, 255)))
    stream = BytesIO()
    bitmap.save(stream, format="PNG")
    return stream.getvalue()


def _body_pos_attr(root: ET.Element, body_name: str, default: str = "0 0 0") -> str:
    """Return a body's position attribute, checking an enclosing MjSpec <frame> wrapper."""
    body = root.find(f".//body[@name='{body_name}']")
    if body is None:
        raise ValueError(f"Body {body_name!r} not found in physics XML.")
    if "pos" in body.attrib:
        return body.attrib["pos"]
    parents = {child: parent for parent in root.iter() for child in parent}
    parent = parents.get(body)
    if parent is not None and parent.tag == "frame" and "pos" in parent.attrib:
        return parent.attrib["pos"]
    return default


def make_scene(meshes: list[dict], physics_xml: Path, add_visuals=None) -> mujoco.MjModel:
    root = ET.fromstring(PRESENTATION_SCENE)
    assets, world = root.find("asset"), root.find("worldbody")
    bodies = {"tower": world, "carriage": world}
    physics = ET.parse(physics_xml)
    phys_root = physics.getroot()
    compliant = phys_root.find(".//body[@name='rail_carriage_left']") is not None
    for side in ("left", "right"):
        source = phys_root.find(f".//body[@name='arm_{side}']")
        if source is None or source.find("joint") is None:
            raise ValueError(f"Missing {side} hinge in {physics_xml}")
        body = ET.SubElement(world, "body", name=side, pos=_body_pos_attr(phys_root, f"arm_{side}"))
        ET.SubElement(body, "joint", name=side, axis=source.find("joint").attrib.get("axis", "0 0 1"))
        ET.SubElement(body, "inertial", pos="0 0 0", mass="1", diaginertia="1 1 1")
        bodies[side] = body
        rail = body
        if compliant:
            rail = ET.SubElement(body, "body", name=f"rail_{side}", pos="0 0 0")
            ET.SubElement(rail, "joint", name=f"rail_slide_{side}", type="slide", axis="0 0 1")
            ET.SubElement(rail, "inertial", pos="0 0 0", mass="1", diaginertia="1 1 1")
        bodies[f"rail_{side}"] = rail
    bodies["rocket"] = ET.SubElement(world, "body", name="rocket")
    ET.SubElement(bodies["rocket"], "freejoint", name="rocket")
    ET.SubElement(bodies["rocket"], "inertial", pos="0 0 0", mass="1", diaginertia="1 1 1")
    if add_visuals is not None:
        add_visuals(bodies["rocket"], physics)
    for i, mesh in enumerate(meshes):
        name = f"cad_{i}"
        ET.SubElement(assets, "mesh", name=name, file=mesh["file"], inertia="shell")
        rgba = " ".join(f"{channel:.5f}" for channel in (*mesh["rgb"], 1))
        ET.SubElement(
            bodies[mesh["body"]],
            "geom",
            type="mesh",
            mesh=name,
            rgba=rgba,
            contype="0",
            conaffinity="0",
            density="0",
        )
    return mujoco.MjModel.from_xml_string(
        ET.tostring(root, encoding="unicode"),
        assets={"concrete.png": concrete_texture()},
    )


def camera(target, distance: float, azimuth: float, elevation: float) -> mujoco.MjvCamera:
    cam = mujoco.MjvCamera()
    cam.lookat[:] = target
    cam.distance, cam.azimuth, cam.elevation = distance, azimuth, elevation
    return cam


def record_hoist_frames(
    meshes: list[dict], rows: pd.DataFrame, physics_xml: Path, output: Path, font_path: str
) -> None:
    @lru_cache(maxsize=None)
    def font(size: int):
        return ImageFont.truetype(font_path, size)

    model = make_scene(meshes, physics_xml)
    data = mujoco.MjData(model)
    addr = [model.joint(name).qposadr.item() for name in ("left", "right", "rocket")]
    has_slides = (
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "rail_slide_left") >= 0
        and {"rail_slide_l_mm", "rail_slide_r_mm"}.issubset(rows.columns)
    )
    slide_addrs = (
        [model.joint(f"rail_slide_{side}").qposadr.item() for side in ("left", "right")] if has_slides else []
    )
    main = camera((0.40, 0, 1.84), 5.30, 127, -7)
    detail = camera((1.26, 0, 2.79), 0.87, 176, -5)
    times = rows.t.to_numpy()
    if np.any(np.diff(times) <= 0):
        raise ValueError("Trajectory timestamps must increase strictly.")
    n_frames = max(2, round((times[-1] - times[0]) * FPS / SPEED))
    frame_times = np.linspace(times[0], times[-1], n_frames)
    indices = np.searchsorted(times, frame_times).clip(max=len(times) - 1)
    output.parent.mkdir(parents=True, exist_ok=True)
    command = _ffmpeg_command(output)
    with (
        mujoco.Renderer(model, HEIGHT, WIDTH) as renderer,
        subprocess.Popen(command, stdin=subprocess.PIPE) as encoder,
    ):
        for index in indices:
            row = rows.iloc[index]
            data.qpos[addr[0]], data.qpos[addr[1]] = row.q_l, row.q_r
            data.qpos[addr[2] : addr[2] + 7] = (
                row.rocket_x,
                row.rocket_y,
                row.rocket_z,
                row.rocket_qw,
                row.rocket_qx,
                row.rocket_qy,
                row.rocket_qz,
            )
            if has_slides:
                data.qpos[slide_addrs] = [row.rail_slide_l_mm * 0.001, row.rail_slide_r_mm * 0.001]
            mujoco.mj_forward(model, data)
            canvas = Image.new("RGB", (WIDTH, HEIGHT), PAPER)
            draw = ImageDraw.Draw(canvas)

            def label(x, y, content, size, color=INK):
                draw.text((x, y), content, fill=color, font=font(size), anchor="lt")

            label(56, 39, "塔架捕获", 53)
            label(305, 56, "捕获脚与承载轨", 35, MUTE)
            draw.text((1864, 60), "TowerCatch   /   MuJoCo", font=font(31), fill=MUTE, anchor="rt")
            label(56, 120, "整机视角", 24, MUTE)
            label(1165, 120, "近景   /   捕获脚与轨面", 24, MUTE)
            views = [(main, (56, 163), (1067, 765)), (detail, (1165, 163), (699, 413))]
            for cam, pos, size in views:
                renderer.update_scene(data, camera=cam)
                view = Image.fromarray(renderer.render())
                canvas.paste(ImageOps.fit(view, size, method=Image.Resampling.LANCZOS), pos)
            label(1165, 612, HOIST_PHASES[row.phase], 45, TEAL)
            draw.text((1864, 633), "世界系 · 向上为正", font=font(24), fill=MUTE, anchor="rt")
            readouts = [
                ("左轨 F", row.support_l_N),
                ("右轨 F", row.support_r_N),
                ("吊绳张力", row.hoist_T),
            ]
            for i, (title, number) in enumerate(readouts):
                y = 704 + i * 76
                draw.line((1165, y - 17, 1864, y - 17), fill="#CFD7D4")
                label(1165, y, title, 32, MUTE)
                if i < 2:
                    label(1165 + font(32).getlength(title), y + 20, "z", 23, MUTE)
                draw.text((1864, y), f"{number:.1f} N", font=font(33), fill=INK, anchor="rt")
            label(56, 969, f"{row.t:0.2f} s", 37)
            label(253, 975, "仿真时间", 25, MUTE)
            draw.rounded_rectangle((449, 988, 1605, 999), radius=5, fill="#D4DBD6")
            now = 449 + round(1156 * (row.t - times[0]) / (times[-1] - times[0]))
            if now > 449:
                draw.rounded_rectangle((449, 988, now, 999), radius=5, fill=TEAL)
            draw.text((1864, 975), "0.5× 慢放", font=font(27), fill=MUTE, anchor="rt")
            encoder.stdin.write(canvas.tobytes())
        encoder.stdin.close()
        if encoder.wait():
            raise RuntimeError("FFmpeg failed to encode the animation.")


def record_hoist_demo(
    trajectory: Path, glb: Path, output: Path, font: str | None = None
) -> tuple[Path, Path]:
    _ensure_ffmpeg()
    font_path = cjk_font(font)
    rows = pd.read_csv(trajectory)
    scene = trajectory.with_name("catch.xml")
    compliant = ET.parse(scene).find(".//body[@name='rail_carriage_left']") is not None
    meshes = export_demo_meshes(glb, trajectory.parent / "meshes", split_rail_carriages=compliant)
    record_hoist_frames(meshes, rows, scene, output, font_path)
    preview = trajectory.with_name("preview.png")
    subprocess.run(
        [
            "ffmpeg",
            "-loglevel",
            "error",
            "-y",
            "-sseof",
            str(-1 / FPS),
            "-i",
            str(output),
            "-frames:v",
            "1",
            str(preview),
        ],
        check=True,
    )
    return output, preview


def add_airframe(rocket: ET.Element, physics: ET.ElementTree, *, include_flange: bool = True) -> None:
    """Visual airframe anchored to the physics model's fixed frame and thrust sites."""
    phys_root = physics.getroot()
    source = phys_root.find(".//body[@name='drone']")
    if source is None:
        raise ValueError("The flight XML must contain the rigidly mounted drone body.")
    airframe_pos = _body_pos_attr(phys_root, "drone", "0 0 1.12") if include_flange else "0 0 0"
    drone = ET.SubElement(rocket, "body", name="airframe", pos=airframe_pos)
    graphite, steel = ".13 .18 .20 1", ".44 .49 .49 1"
    ochre, blade = ".94 .48 .08 1", ".10 .13 .15 1"

    def geom(parent, kind, color, **attrs):
        ET.SubElement(
            parent,
            "geom",
            type=kind,
            rgba=color,
            contype="0",
            conaffinity="0",
            density="0",
            **attrs,
        )

    if include_flange:
        # A flange rests on the 1.0 m CAD crown. Four triangular struts support the deck.
        geom(rocket, "cylinder", graphite, pos="0 0 1.009", size=".121 .009")
        geom(rocket, "cylinder", steel, pos="0 0 1.019", size=".104 .004")
        for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
            start = f"{sx * 0.076} {sy * 0.076} 1.019"
            end = f"{sx * 0.045} {sy * 0.045} 1.109"
            geom(rocket, "capsule", steel, fromto=start + " " + end, size=".011")
            geom(rocket, "cylinder", ochre, pos=f"{sx * 0.076} {sy * 0.076} 1.025", size=".012 .005")
    else:
        geom(drone, "cylinder", graphite, pos="0 0 -.068", size=".055 .012")
    hub = source.find("geom[@name='drone_hub']")
    geom(drone, "box", graphite, pos="0 0 0", size=hub.attrib["size"])
    hx, hy, hz = np.fromstring(hub.attrib["size"], sep=" ")
    geom(drone, "box", ochre, pos=f"0 0 {hz}", size=f"{0.94*hx} {0.93*hy} .007")
    geom(drone, "box", graphite, pos=f"0 0 {hz + .025}", size=f"{0.65*hx} {0.6*hy} .022")
    for i in range(1, 5):
        site = source.find(f"site[@name='rotor_{i}']")
        if site is None:
            raise ValueError(f"Missing thrust site rotor_{i}")
        x, y, z = np.fromstring(site.attrib["pos"], sep=" ")
        radius = float(source.find(f"geom[@name='disk_{i}']").attrib["size"].split()[0])
        boom = source.find(f"geom[@name='boom_{i}']")
        boom_attrs = {k: boom.attrib[k] for k in ("fromto", "pos", "quat", "size") if k in boom.attrib}
        geom(drone, "capsule", graphite, **boom_attrs)
        geom(
            drone,
            "capsule",
            steel,
            fromto=f"{x * 0.23} {y * 0.23} -.038 {x * 0.92} {y * 0.92} {z - .006}",
            size=".010",
        )
        geom(drone, "cylinder", graphite, pos=f"{x} {y} {z - 0.026}", size=".046 .024")
        geom(drone, "cylinder", ochre, pos=f"{x} {y} {z - 0.006}", size=".047 .006")
        rotor = ET.SubElement(drone, "body", name=f"blade_{i}", pos=site.attrib["pos"])
        ET.SubElement(rotor, "joint", name=f"blade_{i}", type="hinge", axis="0 0 1")
        ET.SubElement(rotor, "inertial", pos="0 0 0", mass=".01", diaginertia=".0001 .0001 .0001")
        for sign in (-1, 1):
            geom(
                rotor,
                "ellipsoid",
                blade,
                pos=f"{sign * .51 * radius} {sign * .044 * radius} 0",
                size=f"{.49 * radius} {.14 * radius} .004",
                euler=f"0 0 {sign * 0.025}",
            )
            geom(
                rotor,
                "ellipsoid",
                ochre,
                pos=f"{sign * .92 * radius} {sign * .044 * radius} 0",
                size=f"{.08 * radius} {.085 * radius} .0042",
            )
        geom(rotor, "cylinder", steel, pos="0 0 .003", size=".015 .007")


def rotor_angles(rows: pd.DataFrame) -> np.ndarray:
    # Illustrative angular speed scales with sqrt(thrust). Stop the blades at zero thrust.
    thrust = rows[[f"rotor_{i}_N" for i in range(1, 5)]].to_numpy()
    omega = 3.4 * np.sqrt(np.maximum(0.0, thrust)) * [1, -1, 1, -1]
    dt = np.diff(rows.t.to_numpy())[:, None]
    integrated = np.cumsum(0.5 * (omega[1:] + omega[:-1]) * dt, axis=0)
    return np.vstack((np.zeros(4), integrated)) + [0, 0.8, 2, 0.6]


def project(world, scene, fovy: float, width: int, height: int):
    """Project a world point into the displayed perspective view."""
    cams = scene.camera
    origin = (cams[0].pos + cams[1].pos) / 2
    forward, up = cams[0].forward, cams[0].up
    delta = world - origin
    scale = 0.5 * height / (np.tan(np.deg2rad(fovy) / 2) * (delta @ forward))
    return width / 2 + scale * (delta @ np.cross(forward, up)), height / 2 - scale * (delta @ up)


def record_drone_frames(
    rows: pd.DataFrame, physics: Path, meshes: list[dict], output: Path, preview: Path, font_path: str
) -> None:
    @lru_cache(maxsize=None)
    def font(size: int):
        return ImageFont.truetype(font_path, size)

    times = rows.t.to_numpy()
    if len(times) < 2 or np.any(np.diff(times) <= 0):
        raise ValueError("The replay requires strictly increasing flight timestamps.")
    model = make_scene(meshes, physics, add_airframe)
    model.vis.quality.shadowsize = 3072
    data = mujoco.MjData(model)
    joints = [model.joint(name).qposadr.item() for name in ("left", "right", "rocket")]
    has_slides = (
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "rail_slide_left") >= 0
        and {"rail_slide_l_mm", "rail_slide_r_mm"}.issubset(rows.columns)
    )
    slide_addrs = (
        [model.joint(f"rail_slide_{side}").qposadr.item() for side in ("left", "right")] if has_slides else []
    )
    props = [model.joint(f"blade_{i}").qposadr.item() for i in range(1, 5)]
    source = ET.parse(physics)
    feet = []
    for side in ("left", "right"):
        foot = source.find(f".//geom[@name='foot_{side}']")
        center = np.fromstring(foot.attrib["pos"], sep=" ")
        center[2] -= np.fromstring(foot.attrib["size"], sep=" ")[1]
        feet.append(center)
    angles = rotor_angles(rows)
    phys_root = source.getroot()
    rail_arm = phys_root.find(".//body[@name='arm_left']")
    rail = rail_arm.find(".//site[@name='rail_frame_left']")
    arm_z = float(_body_pos_attr(phys_root, "arm_left").split()[2])
    rail_z = arm_z + float(rail.attrib["pos"].split()[2])
    capture_xy = rows[["ref_x", "ref_y"]].iloc[-1].to_numpy()
    top = max(3.65, rows.drone_z.max() + 0.24)
    wide_target = np.array([(rows.rocket_x.max() - 0.24) / 2, 0, top / 2])
    main_cam = camera(wide_target, 1.49 * top, 108, -9)
    detail_cam = camera((0, 0, 0), 3.45, 113, -36)
    flight_path = rows[["rocket_x", "rocket_y", "rocket_z"]].to_numpy()
    speed = 0.75
    n_frames = max(2, round((times[-1] - times[0]) * FPS / speed))
    frames = np.linspace(times[0], times[-1], n_frames)
    indices = np.searchsorted(times, frames).clip(max=len(times) - 1)
    output.parent.mkdir(parents=True, exist_ok=True)
    preview.parent.mkdir(parents=True, exist_ok=True)
    command = _ffmpeg_command(output)
    ref, actual = rows.ref_z.to_numpy(), rows.rocket_z.to_numpy()
    lo, hi = min(ref.min(), actual.min()) - 0.015, max(ref.max(), actual.max()) + 0.015
    gx, gy, gw, gh = 1188, 714, 669, 83
    xs = gx + gw * (times - times[0]) / (times[-1] - times[0])

    def ordinate(z):
        return gy + gh * (hi - z) / (hi - lo)

    track = np.linspace(0, len(rows) - 1, min(320, len(rows)), dtype=int)

    with (
        mujoco.Renderer(model, HEIGHT, WIDTH) as renderer,
        subprocess.Popen(command, stdin=subprocess.PIPE) as encoder,
    ):
        for frame_no, index in enumerate(indices):
            row = rows.iloc[index]
            data.qpos[joints[0]], data.qpos[joints[1]] = row.q_l, row.q_r
            data.qpos[joints[2] : joints[2] + 7] = [
                row.rocket_x,
                row.rocket_y,
                row.rocket_z,
                row.rocket_qw,
                row.rocket_qx,
                row.rocket_qy,
                row.rocket_qz,
            ]
            data.qpos[props] = angles[index]
            slide_m = (
                np.array([row.rail_slide_l_mm, row.rail_slide_r_mm]) * 0.001 if has_slides else np.zeros(2)
            )
            if has_slides:
                data.qpos[slide_addrs] = slide_m
            mujoco.mj_forward(model, data)
            canvas = Image.new("RGB", (WIDTH, HEIGHT), PAPER)
            draw = ImageDraw.Draw(canvas)

            def label(x, y, value, size, color=INK, anchor="lt"):
                draw.text((x, y), value, font=font(size), fill=color, anchor=anchor)

            label(45, 36, "四旋翼携带一级箭体", 51)
            label(1875, 56, "TowerCatch   /   MuJoCo", 29, MUTE, "rt")
            booster = data.body("rocket")
            foot_world = np.asarray(feet) @ booster.xmat.reshape(3, 3).T + booster.xpos
            clearance = float(np.min(foot_world[:, 2] - (rail_z + slide_m)))
            offset_xy = np.linalg.norm(flight_path[index, :2] - capture_xy)
            label(45, 131, "塔架全景", 29, MUTE)
            label(261, 132, f"距捕获中心  {offset_xy:.2f} m", 26, MUTE)
            label(1140, 132, "箭体中心航迹", 26, TEAL, "rt")
            # Keep a fixed world view through the approach, then ease toward the tower.
            # Smoothstep keeps both cameras still at either end of each move.
            s = np.clip((0.46 - clearance) / 0.42, 0, 1)
            blend = s * s * (3 - 2 * s)
            main_cam.lookat[:] = (1 - blend) * wide_target + blend * np.array([0.60, 0, 1.91])
            main_cam.distance = (1 - blend) * 1.49 * top + blend * 5.46
            close_target = np.r_[capture_xy, rail_z + 0.035]
            detail_cam.lookat[:] = (1 - blend) * (booster.xpos + [0, 0, 0.09]) + blend * close_target
            detail_cam.distance = (1 - blend) * 3.45 + blend * 0.92
            detail_cam.azimuth = 113 + blend * 59
            detail_cam.elevation = -36 + blend * 29
            label(1188, 131, "飞行器跟拍" if blend < 0.5 else "捕获脚与承载轨", 29, MUTE)
            label(1875, 132, f"脚底距轨面  {clearance:.2f} m", 26, MUTE, "rt")
            renderer.update_scene(data, camera=main_cam)
            view = Image.fromarray(renderer.render())
            past = np.append(track[track < index], index)
            if len(past) > 1:
                u, v = project(flight_path[past], renderer.scene, model.vis.global_.fovy, WIDTH, HEIGHT)
                ImageDraw.Draw(view).line(list(zip(u, v)), fill=TEAL, width=4)
            canvas.paste(ImageOps.fit(view, (1095, 780), method=Image.Resampling.LANCZOS), (45, 180))
            renderer.update_scene(data, camera=detail_cam)
            view = Image.fromarray(renderer.render())
            if blend > 0.70:
                for world in foot_world:
                    u, v = project(world, renderer.scene, model.vis.global_.fovy, WIDTH, HEIGHT)
                    ring = (u - 29, v - 29, u + 29, v + 29)
                    marker = ImageDraw.Draw(view)
                    marker.ellipse(ring, outline="#20313E", width=12)
                    marker.ellipse(ring, outline="#FCE396", width=8)
            canvas.paste(ImageOps.fit(view, (687, 384), method=Image.Resampling.LANCZOS), (1188, 180))
            label(1188, 585, DRONE_PHASES[row.phase], 38, TEAL)
            label(1875, 594, f"总推力   {row.drone_thrust_N:.1f} N", 30, INK, "rt")
            label(1188, 666, "箭体中心高度", 26, MUTE)
            for x, word, color in [(1509, "参考", REFERENCE), (1661, "实测", TEAL)]:
                if word == "参考":
                    for k in (0, 15):
                        draw.line((x + k, 680, x + k + 9, 680), fill=color, width=3)
                else:
                    draw.line((x, 680, x + 24, 680), fill=color, width=4)
                label(x + 38, 666, word, 24, MUTE)
            draw.line((gx, gy + gh, gx + gw, gy + gh), fill="#CED7D4")
            if len(past) > 1:
                draw.line(list(zip(xs[past], ordinate(actual[past]))), fill=TEAL, width=4)
            for x in range(gx, gx + gw, 18):
                x2 = min(x + 9, gx + gw)
                draw.line(
                    (x, ordinate(np.interp(x, xs, ref)), x2, ordinate(np.interp(x2, xs, ref))),
                    fill=REFERENCE,
                    width=3,
                )
            x, y = xs[index], ordinate(actual[index])
            draw.ellipse((x - 6, y - 6, x + 6, y + 6), fill=TEAL)
            label(1188, 816, f"实测 {row.rocket_z:.3f} m", 27)
            supported = row.phase in ("seating", "transfer", "hold")
            error_mm = (row.rocket_z - row.ref_z) * 1000
            readout = "落座后参考下移预压" if supported else f"高度误差 {error_mm:+.1f} mm"
            label(1875, 816, readout, 27, MUTE, "rt")
            draw.line((1188, 866, 1875, 866), fill="#CED7D4")
            label(1188, 885, "轨道对箭体的支撑力 · 世界 +Z 向上", 26, MUTE)
            label(1188, 926, f"左轨   {row.support_l_N:.1f} N", 29)
            label(1875, 926, f"右轨   {row.support_r_N:.1f} N", 29, INK, "rt")
            label(45, 1001, f"{row.t:.2f} s", 33)
            label(204, 1007, "仿真时间", 24, MUTE)
            draw.rounded_rectangle((383, 1017, 1653, 1026), radius=5, fill="#D0D9D5")
            end = 383 + 1270 * (row.t - times[0]) / (times[-1] - times[0])
            draw.rounded_rectangle((383, 1017, end, 1026), radius=5, fill=TEAL)
            label(1875, 1005, "0.75× 慢放", 26, MUTE, "rt")
            encoder.stdin.write(canvas.tobytes())
            if frame_no == 0:
                canvas.save(preview)
        encoder.stdin.close()
        if encoder.wait():
            raise RuntimeError("FFmpeg failed to encode the drone replay.")


def record_drone_demo(
    trajectory: Path, glb: Path, output: Path, font: str | None = None
) -> tuple[Path, Path]:
    _ensure_ffmpeg()
    font_path = cjk_font(font)
    rows = pd.read_csv(trajectory)
    scene = trajectory.with_name("catch.xml")
    compliant = ET.parse(scene).find(".//body[@name='rail_carriage_left']") is not None
    meshes = export_demo_meshes(glb, trajectory.parent / "meshes", split_rail_carriages=compliant)
    preview = trajectory.with_name("preview.png")
    record_drone_frames(rows, scene, meshes, output, preview, font_path)
    return output, preview
