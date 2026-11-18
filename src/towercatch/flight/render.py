"""MuJoCo 3D spatial trajectory scene renders and video replay for free-flight benchmarks."""

from __future__ import annotations

from functools import lru_cache
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import pandas as pd
from PIL import Image, ImageDraw, ImageFont, ImageOps

from ..config import project_root
from ..rail.meshes import export_demo_meshes
from ..rail.replay import (
    FPS,
    HEIGHT,
    INK,
    MUTE,
    PAPER,
    TEAL,
    WIDTH,
    _ensure_ffmpeg,
    _ffmpeg_command,
    add_airframe,
    camera,
    cjk_font,
    concrete_texture,
    rotor_angles,
)
from .benchmark import wind_wrench

DEFAULT_GLB = project_root() / "cad" / "exports" / "TowerCatch_parallel.glb"

_NOMINAL_CASE = "Case_3_Nominal_DragFlatSE3"
_DISTURBED_CASES = (
    (
        "Case_5_Disturbed_DragFlatSE3",
        "计阻平坦 SE(3)（无抗扰补偿）",
        "#D55E00",
        (0.835, 0.369, 0.0, 0.96),
        "下沉与顺风漂移显著",
    ),
    (
        "Case_6_Disturbed_AdaptiveSE3",
        "几何自适应 SE(3)",
        "#8E44AD",
        (0.557, 0.267, 0.678, 0.96),
        "积分自适应渐进拉回",
    ),
    (
        "Case_7_Disturbed_DOB_SE3",
        "动量扰动观测 SE(3)",
        "#005596",
        (0.0, 0.333, 0.588, 0.98),
        "快速辨识外扰紧贴参考环",
    ),
)

_REF_HEX = "#2F3D4C"
_REF_3D_RGBA = (0.18, 0.24, 0.30, 0.88)
_REF_GROUND_RGBA = (0.35, 0.42, 0.46, 0.28)
_TEAL_3D_RGBA = (0.0, 0.49, 0.47, 0.96)
_WIND_ARROW_RGBA = (0.14, 0.48, 0.82, 0.82)

_FREE_FLIGHT_SCENE_XML = f"""
<mujoco model="Free-flight presentation">
  <compiler angle="radian"/>
  <statistic center="0.0 0.0 2.0" extent="4.4"/>
  <visual>
    <global offwidth="{WIDTH}" offheight="{HEIGHT}"/>
    <quality shadowsize="4096" offsamples="4"/>
    <map shadowclip="2.2" shadowscale="1" znear="0.02" zfar="40" haze="0.18"/>
    <headlight active="1" ambient="0.42 0.44 0.48" diffuse="0.36 0.36 0.38" specular="0.16 0.16 0.16"/>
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
    <light pos="2.0 -3.0 7.0" dir="-0.25 0.35 -0.90" directional="true" castshadow="true"
           diffuse="0.64 0.60 0.53" specular="0.18 0.17 0.16" ambient="0.07 0.07 0.07"/>
    <light pos="-2.0 2.0 4.5" dir="0.40 -0.50 -0.77" directional="true" castshadow="false"
           diffuse="0.22 0.25 0.32" specular="0.12 0.14 0.16"/>
    <geom type="plane" size="0 0 0.01" material="concrete" contype="0" conaffinity="0"/>
  </worldbody>
</mujoco>
"""


def _resolve_glb(glb: Path | None) -> Path | None:
    if glb is None:
        return None
    path = Path(glb)
    return path if path.is_file() else None


def _xml_has_booster(physics_xml: Path) -> bool:
    tree = ET.parse(physics_xml)
    return tree.getroot().find(".//body[@name='booster']") is not None


def _add_procedural_booster(rocket: ET.Element) -> None:
    parts = (
        ("shell", "0 0 0", "0.125 1.0", "0.93 0.94 0.95 1"),
        ("skirt", "0 0 -0.96", "0.127 0.04", "0.20 0.24 0.27 1"),
        ("ring", "0 0 0.764", "0.130 0.022", "0.32 0.37 0.41 1"),
    )
    for name, pos, size, rgba in parts:
        ET.SubElement(
            rocket,
            "geom",
            name=name,
            type="cylinder",
            pos=pos,
            size=size,
            rgba=rgba,
            contype="0",
            conaffinity="0",
            density="0",
        )


def make_flight_scene(
    physics_xml: Path,
    glb: Path | None = None,
    mesh_dir: Path | None = None,
) -> mujoco.MjModel:
    """Build an obstacle-free MuJoCo scene for booster-carrying or bare quadrotor flight."""
    physics_xml = Path(physics_xml)
    physics = ET.parse(physics_xml)
    has_booster = physics.getroot().find(".//body[@name='booster']") is not None
    root = ET.fromstring(_FREE_FLIGHT_SCENE_XML)
    assets, world = root.find("asset"), root.find("worldbody")

    rocket = ET.SubElement(world, "body", name="rocket")
    ET.SubElement(rocket, "freejoint", name="rocket")
    ET.SubElement(rocket, "inertial", pos="0 0 0", mass="1", diaginertia="1 1 1")
    add_airframe(rocket, physics, include_flange=has_booster)

    if has_booster:
        if glb is not None and Path(glb).is_file():
            target_mesh_dir = Path(mesh_dir) if mesh_dir is not None else physics_xml.parent / "meshes"
            meshes = [m for m in export_demo_meshes(Path(glb), target_mesh_dir) if m["body"] == "rocket"]
            for i, mesh in enumerate(meshes):
                name = f"cad_rocket_{i}"
                ET.SubElement(assets, "mesh", name=name, file=mesh["file"], inertia="shell")
                rgba = " ".join(f"{channel:.5f}" for channel in (*mesh["rgb"], 1.0))
                ET.SubElement(
                    rocket,
                    "geom",
                    type="mesh",
                    mesh=name,
                    rgba=rgba,
                    contype="0",
                    conaffinity="0",
                    density="0",
                )
        else:
            _add_procedural_booster(rocket)

    return mujoco.MjModel.from_xml_string(
        ET.tostring(root, encoding="unicode"),
        assets={"concrete.png": concrete_texture()},
    )


def _sample_points(points: np.ndarray, max_points: int = 180) -> np.ndarray:
    if len(points) <= max_points:
        return points
    idx = np.unique(np.linspace(0, len(points) - 1, max_points, dtype=int))
    return points[idx]


def _append_connector(
    scene: mujoco.MjvScene,
    geom_type: int,
    radius: float,
    p0: np.ndarray,
    p1: np.ndarray,
    rgba: tuple[float, float, float, float],
    *,
    emission: float = 0.28,
) -> None:
    if scene.ngeom >= scene.maxgeom:
        return
    if float(np.linalg.norm(p1 - p0)) < 1e-6:
        return
    geom = scene.geoms[scene.ngeom]
    mujoco.mjv_initGeom(
        geom,
        geom_type,
        np.zeros(3),
        np.zeros(3),
        np.eye(3).ravel(),
        np.asarray(rgba, dtype=np.float32),
    )
    mujoco.mjv_connector(
        geom,
        geom_type,
        float(radius),
        np.asarray(p0, dtype=float),
        np.asarray(p1, dtype=float),
    )
    geom.category = int(mujoco.mjtCatBit.mjCAT_DECOR)
    geom.emission = float(emission)
    scene.ngeom += 1


def _add_polyline_3d(
    scene: mujoco.MjvScene,
    points: np.ndarray,
    radius: float,
    rgba: tuple[float, float, float, float],
    *,
    dashed: bool = False,
    emission: float = 0.28,
    max_points: int = 180,
) -> None:
    sampled = _sample_points(points, max_points=max_points)
    if len(sampled) < 2:
        return
    step = 2 if dashed else 1
    for i in range(0, len(sampled) - 1, step):
        _append_connector(
            scene,
            int(mujoco.mjtGeom.mjGEOM_CAPSULE),
            radius,
            sampled[i],
            sampled[i + 1],
            rgba,
            emission=emission,
        )


def _add_ground_projection(
    scene: mujoco.MjvScene,
    points: np.ndarray,
    rgba: tuple[float, float, float, float],
    *,
    dashed: bool = False,
    radius: float = 0.0055,
    z_height: float = 0.008,
) -> None:
    ground = points.copy()
    ground[:, 2] = z_height
    _add_polyline_3d(
        scene,
        ground,
        radius,
        rgba,
        dashed=dashed,
        emission=0.12,
        max_points=140,
    )


def _add_wind_arrows(scene: mujoco.MjvScene, force_xy: np.ndarray, *, has_booster: bool = True) -> None:
    norm = float(np.linalg.norm(force_xy))
    if norm < 1e-6:
        return
    direction = np.array([force_xy[0] / norm, force_xy[1] / norm, 0.0], dtype=float)
    length = 0.44 + 0.045 * min(norm, 6.0)
    z_levels = (3.18, 2.64, 2.10) if has_booster else (2.78, 2.34, 1.90)
    origins = (
        np.array([1.62, -0.48, z_levels[0]]),
        np.array([1.68, -0.32, z_levels[1]]),
        np.array([1.62, -0.16, z_levels[2]]),
    )
    for start in origins:
        _append_connector(
            scene,
            int(mujoco.mjtGeom.mjGEOM_ARROW),
            0.020,
            start,
            start + length * direction,
            _WIND_ARROW_RGBA,
            emission=0.25,
        )


def _pose_array(df: pd.DataFrame) -> np.ndarray:
    pose_cols = [
        "rocket_x",
        "rocket_y",
        "rocket_z",
        "rocket_qw",
        "rocket_qx",
        "rocket_qy",
        "rocket_qz",
    ]
    if all(col in df.columns for col in pose_cols):
        return df[pose_cols].to_numpy()
    pos = df[["com_x", "com_y", "com_z"]].to_numpy()
    quat = np.tile(np.array([1.0, 0.0, 0.0, 0.0]), (len(df), 1))
    return np.hstack((pos, quat))


def _set_state(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    rocket_adr: int,
    blade_adrs: list[int],
    pose: np.ndarray,
    blades: np.ndarray,
) -> None:
    data.qpos[rocket_adr : rocket_adr + 7] = pose
    data.qpos[blade_adrs] = blades
    mujoco.mj_forward(model, data)


def _draw_legend_sample(
    draw: ImageDraw.ImageDraw,
    x: int,
    y: int,
    color: str,
    label: str,
    font_obj: ImageFont.FreeTypeFont,
    *,
    dashed: bool = False,
    arrow: bool = False,
) -> None:
    if arrow:
        draw.line((x, y, x + 28, y), fill=color, width=4)
        draw.polygon([(x + 34, y), (x + 22, y - 6), (x + 22, y + 6)], fill=color)
    elif dashed:
        for k in (0, 14, 28):
            draw.line((x + k, y, x + k + 8, y), fill=color, width=4)
    else:
        draw.line((x, y, x + 34, y), fill=color, width=5)
    draw.text((x + 44, y), label, font=font_obj, fill=MUTE, anchor="lm")


def _load_case_metrics(case_dir: Path, df: pd.DataFrame) -> tuple[float, float, float]:
    summary_path = case_dir / "summary.json"
    if summary_path.is_file():
        s = json.loads(summary_path.read_text(encoding="utf-8"))
        return (
            float(s["pos_rmse_mm"]),
            float(s["terminal_pos_error_mm"]),
            float(s["peak_rotor_thrust_N"]),
        )
    rmse = float(np.sqrt(np.mean(df["pos_error_mm"] ** 2)))
    term = float(df["pos_error_mm"].iloc[-1])
    peak = float(df["max_rotor_N"].max())
    return rmse, term, peak


def render_lemniscate_sequence(
    bench_dir: Path,
    output: Path,
    glb: Path | None = DEFAULT_GLB,
    font: str | None = None,
) -> Path:
    """Render a 3-panel MuJoCo 3D spatial sequence of nominal 3D Lemniscate flight."""
    bench_dir, output = Path(bench_dir), Path(output)
    case_dir = bench_dir / _NOMINAL_CASE
    xml_path = case_dir / "flight.xml"
    has_booster = _xml_has_booster(xml_path)
    df = pd.read_csv(case_dir / "trajectory.csv")
    font_path = cjk_font(font)

    @lru_cache(maxsize=None)
    def get_font(size: int) -> ImageFont.FreeTypeFont:
        return ImageFont.truetype(font_path, size)

    model = make_flight_scene(xml_path, glb=_resolve_glb(glb), mesh_dir=bench_dir / "_meshes")
    data = mujoco.MjData(model)
    rocket_adr = int(model.joint("rocket").qposadr.item())
    blade_adrs = [int(model.joint(f"blade_{i}").qposadr.item()) for i in range(1, 5)]

    poses = _pose_array(df)
    blades = rotor_angles(df)
    ref_pts = df[["ref_x", "ref_y", "ref_z"]].to_numpy()
    com_pts = df[["com_x", "com_y", "com_z"]].to_numpy()
    times = df["t"].to_numpy()
    rmse_mm, _, peak_rotor = _load_case_metrics(case_dir, df)

    cam = (
        camera((0.0, 0.02, 2.04), 6.20, 124, -23)
        if has_booster
        else camera((0.0, 0.02, 1.45), 5.55, 124, -23)
    )
    panels = [
        (5.40, "t = 5.40 s  ·  右叶顶点俯冲", None),
        (7.50, "t = 7.50 s  ·  中心交叉急转", None),
        (
            10.80,
            "t = 10.80 s  ·  左叶回环归中",
            f"全程位置 RMSE {rmse_mm:.2f} mm  ·  峰值单桨推力 {peak_rotor:.1f} N",
        ),
    ]

    canvas_w, canvas_h = 2040, 860
    panel_w, panel_h = 632, 610
    render_w, render_h = 948, 915
    canvas = Image.new("RGB", (canvas_w, canvas_h), PAPER)
    draw = ImageDraw.Draw(canvas)

    cfg_lbl = "携一级箭体 16.0 kg" if has_booster else "裸四旋翼 4.0 kg"
    draw.text(
        (42, 34),
        f"无塔架自由飞行测评（{cfg_lbl}） ·  名义三维 8 字机动（计阻平坦 SE(3)）",
        font=get_font(33),
        fill=INK,
        anchor="lt",
    )
    _draw_legend_sample(draw, 1490, 52, _REF_HEX, "参考三维 8 字轨迹", get_font(22), dashed=True)
    _draw_legend_sample(draw, 1775, 52, TEAL, "实飞质心航迹", get_font(22))

    with mujoco.Renderer(model, render_h, render_w) as renderer:
        for idx, (t_req, heading, summary_line) in enumerate(panels):
            row_idx = int(np.searchsorted(times, t_req).clip(0, len(times) - 1))
            _set_state(model, data, rocket_adr, blade_adrs, poses[row_idx], blades[row_idx])
            renderer.update_scene(data, camera=cam)
            _add_ground_projection(renderer.scene, ref_pts, _REF_GROUND_RGBA, dashed=True)
            _add_polyline_3d(renderer.scene, ref_pts, 0.007, _REF_3D_RGBA, dashed=True)
            _add_ground_projection(renderer.scene, com_pts[: row_idx + 1], (0.0, 0.49, 0.47, 0.24))
            _add_polyline_3d(renderer.scene, com_pts[: row_idx + 1], 0.015, _TEAL_3D_RGBA)
            view = Image.fromarray(renderer.render()).resize(
                (panel_w, panel_h), resample=Image.Resampling.LANCZOS
            )

            x0 = 42 + idx * (panel_w + 30)
            y0 = 108
            canvas.paste(view, (x0, y0))
            draw.rectangle((x0, y0, x0 + panel_w, y0 + panel_h), outline="#CBD5D1", width=2)
            draw.text((x0 + 6, y0 + panel_h + 22), heading, font=get_font(27), fill=INK, anchor="lt")
            if summary_line is not None:
                sub = summary_line
            else:
                row = df.iloc[row_idx]
                sub = f"瞬时误差 {row.pos_error_mm:.2f} mm  ·  姿态误差 {row.att_error_deg:.3f}°"
            draw.text((x0 + 6, y0 + panel_h + 62), sub, font=get_font(21), fill=MUTE, anchor="lt")

    output.parent.mkdir(parents=True, exist_ok=True)
    canvas.save(output)
    return output


def render_disturbed_scene(
    bench_dir: Path,
    output: Path,
    glb: Path | None = DEFAULT_GLB,
    font: str | None = None,
) -> Path:
    """Render a 3-panel MuJoCo 3D comparison under crosswind and +15% mass mismatch."""
    bench_dir, output = Path(bench_dir), Path(output)
    font_path = cjk_font(font)

    @lru_cache(maxsize=None)
    def get_font(size: int) -> ImageFont.FreeTypeFont:
        return ImageFont.truetype(font_path, size)

    first_case_xml = bench_dir / _DISTURBED_CASES[0][0] / "flight.xml"
    has_booster = _xml_has_booster(first_case_xml)
    model = make_flight_scene(
        first_case_xml,
        glb=_resolve_glb(glb),
        mesh_dir=bench_dir / "_meshes",
    )
    data = mujoco.MjData(model)
    rocket_adr = int(model.joint("rocket").qposadr.item())
    blade_adrs = [int(model.joint(f"blade_{i}").qposadr.item()) for i in range(1, 5)]

    t_snap = 8.30
    wind_f, _ = wind_wrench(t_snap)
    cam = (
        camera((0.0, 0.02, 2.02), 5.95, 62, -23)
        if has_booster
        else camera((0.0, 0.02, 1.45), 5.55, 62, -23)
    )

    canvas_w, canvas_h = 2040, 900
    panel_w, panel_h = 632, 610
    render_w, render_h = 948, 915
    canvas = Image.new("RGB", (canvas_w, canvas_h), PAPER)
    draw = ImageDraw.Draw(canvas)

    cfg_lbl = "携一级箭体 16.0 kg（-17.7 N）" if has_booster else "裸四旋翼 4.0 kg（-5.9 N）"
    draw.text(
        (42, 34),
        f"受扰自由飞行鲁棒测评（{cfg_lbl}） ·  时变横风 + 质量 +15% 失配",
        font=get_font(31),
        fill=INK,
        anchor="lt",
    )
    _draw_legend_sample(draw, 1345, 52, _REF_HEX, "参考三维 8 字环", get_font(21), dashed=True)
    _draw_legend_sample(draw, 1595, 52, "#267AC7", "时变横风矢量", get_font(21), arrow=True)
    _draw_legend_sample(draw, 1815, 52, "#005596", "实飞全程航迹", get_font(21))

    with mujoco.Renderer(model, render_h, render_w) as renderer:
        for idx, (case_id, label, hex_color, rgba, behavior) in enumerate(_DISTURBED_CASES):
            case_dir = bench_dir / case_id
            df = pd.read_csv(case_dir / "trajectory.csv")
            times = df["t"].to_numpy()
            row_idx = int(np.searchsorted(times, t_snap).clip(0, len(times) - 1))
            poses = _pose_array(df)
            blades = rotor_angles(df)
            ref_pts = df[["ref_x", "ref_y", "ref_z"]].to_numpy()
            com_pts = df[["com_x", "com_y", "com_z"]].to_numpy()
            rmse_mm, term_mm, _ = _load_case_metrics(case_dir, df)

            _set_state(model, data, rocket_adr, blade_adrs, poses[row_idx], blades[row_idx])
            renderer.update_scene(data, camera=cam)
            _add_ground_projection(renderer.scene, ref_pts, _REF_GROUND_RGBA, dashed=True)
            _add_polyline_3d(renderer.scene, ref_pts, 0.007, _REF_3D_RGBA, dashed=True)
            _add_ground_projection(
                renderer.scene,
                com_pts,
                (rgba[0], rgba[1], rgba[2], 0.28),
                radius=0.0065,
            )
            _add_polyline_3d(renderer.scene, com_pts, 0.015, rgba, emission=0.25)
            _add_wind_arrows(renderer.scene, wind_f[:2], has_booster=has_booster)
            view = Image.fromarray(renderer.render()).resize(
                (panel_w, panel_h), resample=Image.Resampling.LANCZOS
            )

            x0 = 42 + idx * (panel_w + 30)
            y0 = 108
            canvas.paste(view, (x0, y0))
            draw.rectangle((x0, y0, x0 + panel_w, y0 + panel_h), outline="#CBD5D1", width=2)
            draw.rectangle((x0, y0 + panel_h + 24, x0 + 10, y0 + panel_h + 56), fill=hex_color)
            draw.text((x0 + 22, y0 + panel_h + 22), label, font=get_font(27), fill=INK, anchor="lt")
            note = f"全程 RMSE {rmse_mm:.1f} mm  ·  终值 {term_mm:.1f} mm  ·  {behavior}"
            draw.text((x0 + 6, y0 + panel_h + 68), note, font=get_font(20), fill=MUTE, anchor="lt")

    output.parent.mkdir(parents=True, exist_ok=True)
    canvas.save(output)
    return output


def render_payload_scene_comparison(
    bench_dir: Path,
    output: Path,
    glb: Path | None = DEFAULT_GLB,
    font: str | None = None,
) -> Path:
    """Render a 2x2 MuJoCo 3D comparison across bare-drone (4 kg) and booster-carrying (16 kg)."""
    bench_dir, output = Path(bench_dir), Path(output)
    bare_dir = bench_dir / "bare_drone"
    booster_dir = bench_dir / "with_booster"
    font_path = cjk_font(font)

    @lru_cache(maxsize=None)
    def get_font(size: int) -> ImageFont.FreeTypeFont:
        return ImageFont.truetype(font_path, size)

    t_snap = 8.30
    wind_f, _ = wind_wrench(t_snap)
    resolved_glb = _resolve_glb(glb)
    mesh_dir = bench_dir / "_meshes"

    bare_model = make_flight_scene(
        bare_dir / "Case_7_Disturbed_DOB_SE3" / "flight.xml",
        glb=resolved_glb,
        mesh_dir=mesh_dir,
    )
    booster_model = make_flight_scene(
        booster_dir / "Case_7_Disturbed_DOB_SE3" / "flight.xml",
        glb=resolved_glb,
        mesh_dir=mesh_dir,
    )

    canvas_w, canvas_h = 2040, 1260
    panel_w, panel_h = 950, 450
    render_w, render_h = 1425, 675
    canvas = Image.new("RGB", (canvas_w, canvas_h), PAPER)
    draw = ImageDraw.Draw(canvas)

    draw.text(
        (48, 28),
        "不带一级箭体 vs 带一级箭体  ·  受扰 3D 空间鲁棒对比（时变横风 + 15% 质量失配）",
        font=get_font(33),
        fill=INK,
        anchor="lt",
    )
    _draw_legend_sample(draw, 1340, 46, _REF_HEX, "参考环", get_font(20), dashed=True)
    _draw_legend_sample(draw, 1480, 46, "#267AC7", "横风", get_font(20), arrow=True)
    _draw_legend_sample(draw, 1605, 46, "#D55E00", "无补偿", get_font(20))
    _draw_legend_sample(draw, 1755, 46, "#005596", "扰动观测 SE(3)", get_font(20))

    rows_cfg = [
        (
            bare_dir,
            bare_model,
            False,
            camera((0.0, 0.02, 1.38), 4.95, 62, -23),
            96,
            "构型 A · 不带一级箭体（裸四旋翼 4.0 kg · 受扰质量失配 -5.9 N）",
        ),
        (
            booster_dir,
            booster_model,
            True,
            camera((0.0, 0.02, 2.00), 5.65, 62, -23),
            668,
            "构型 B · 带一级箭体（携箭组合体 16.0 kg · 受扰质量失配 -17.7 N）",
        ),
    ]
    cols_cfg = [
        (
            "Case_5_Disturbed_DragFlatSE3",
            "计阻平坦 SE(3)（无抗扰补偿）",
            "#D55E00",
            (0.835, 0.369, 0.0, 0.96),
        ),
        (
            "Case_7_Disturbed_DOB_SE3",
            "动量扰动观测 SE(3)（Momentum DOB）",
            "#005596",
            (0.0, 0.333, 0.588, 0.98),
        ),
    ]

    for cfg_dir, model, has_booster, cam, y_hdr, row_heading in rows_cfg:
        draw.text((48, y_hdr), row_heading, font=get_font(25), fill=TEAL, anchor="lt")
        data = mujoco.MjData(model)
        rocket_adr = int(model.joint("rocket").qposadr.item())
        blade_adrs = [int(model.joint(f"blade_{i}").qposadr.item()) for i in range(1, 5)]
        y0 = y_hdr + 38
        with mujoco.Renderer(model, render_h, render_w) as renderer:
            for col_idx, (case_id, ctrl_label, hex_color, rgba) in enumerate(cols_cfg):
                case_dir = cfg_dir / case_id
                df = pd.read_csv(case_dir / "trajectory.csv")
                times = df["t"].to_numpy()
                row_idx = int(np.searchsorted(times, t_snap).clip(0, len(times) - 1))
                poses = _pose_array(df)
                blades = rotor_angles(df)
                ref_pts = df[["ref_x", "ref_y", "ref_z"]].to_numpy()
                com_pts = df[["com_x", "com_y", "com_z"]].to_numpy()
                rmse_mm, term_mm, peak_r = _load_case_metrics(case_dir, df)

                _set_state(model, data, rocket_adr, blade_adrs, poses[row_idx], blades[row_idx])
                renderer.update_scene(data, camera=cam)
                _add_ground_projection(renderer.scene, ref_pts, _REF_GROUND_RGBA, dashed=True)
                _add_polyline_3d(renderer.scene, ref_pts, 0.007, _REF_3D_RGBA, dashed=True)
                _add_ground_projection(
                    renderer.scene,
                    com_pts,
                    (rgba[0], rgba[1], rgba[2], 0.28),
                    radius=0.0065,
                )
                _add_polyline_3d(renderer.scene, com_pts, 0.015, rgba, emission=0.25)
                _add_wind_arrows(renderer.scene, wind_f[:2], has_booster=has_booster)
                view = Image.fromarray(renderer.render()).resize(
                    (panel_w, panel_h), resample=Image.Resampling.LANCZOS
                )

                x0 = 48 + col_idx * (panel_w + 44)
                canvas.paste(view, (x0, y0))
                draw.rectangle((x0, y0, x0 + panel_w, y0 + panel_h), outline="#CBD5D1", width=2)
                draw.rectangle((x0, y0 + panel_h + 12, x0 + 9, y0 + panel_h + 40), fill=hex_color)
                draw.text((x0 + 20, y0 + panel_h + 10), ctrl_label, font=get_font(23), fill=INK, anchor="lt")
                pct = peak_r / 65.0 * 100.0
                note = (
                    f"全程 RMSE {rmse_mm:.1f} mm  ·  终值 {term_mm:.1f} mm  ·  "
                    f"峰值推力 {peak_r:.1f} / 65 N（{pct:.0f}%）"
                )
                draw.text((x0 + 20, y0 + panel_h + 42), note, font=get_font(19), fill=MUTE, anchor="lt")

    output.parent.mkdir(parents=True, exist_ok=True)
    canvas.save(output)
    return output


def render_flight_scenes(
    bench_dir: Path,
    glb: Path | None = DEFAULT_GLB,
    font: str | None = None,
) -> list[Path]:
    """Render 3D spatial scenes for single-payload or dual-payload benchmark directories."""
    bench_dir = Path(bench_dir)
    bare_dir = bench_dir / "bare_drone"
    booster_dir = bench_dir / "with_booster"
    if bare_dir.is_dir() and booster_dir.is_dir():
        saved: list[Path] = []
        for sub_dir in (bare_dir, booster_dir):
            saved.append(
                render_lemniscate_sequence(
                    sub_dir, sub_dir / "lemniscate_sequence.png", glb=glb, font=font
                )
            )
            saved.append(
                render_disturbed_scene(sub_dir, sub_dir / "disturbed_scene.png", glb=glb, font=font)
            )
        saved.append(
            render_payload_scene_comparison(
                bench_dir, bench_dir / "payload_scene_comparison.png", glb=glb, font=font
            )
        )
        return saved

    return [
        render_lemniscate_sequence(
            bench_dir, bench_dir / "lemniscate_sequence.png", glb=glb, font=font
        ),
        render_disturbed_scene(
            bench_dir, bench_dir / "disturbed_scene.png", glb=glb, font=font
        ),
    ]


def _draw_thrust_bar(
    draw: ImageDraw.ImageDraw,
    x: int,
    y: int,
    width: int,
    thrust_n: float,
    color: str,
    label_text: str,
    font_s: ImageFont.FreeTypeFont,
) -> None:
    draw.text((x, y), label_text, font=font_s, fill=INK, anchor="lt")
    draw.text((x + width, y), f"{thrust_n:.1f} / 65.0 N", font=font_s, fill=MUTE, anchor="rt")
    bar_y = y + 32
    draw.rounded_rectangle((x, bar_y, x + width, bar_y + 14), radius=6, fill="#DCE3DF")
    fill_w = max(8, round(width * np.clip(thrust_n / 65.0, 0.0, 1.0)))
    draw.rounded_rectangle((x, bar_y, x + fill_w, bar_y + 14), radius=6, fill=color)


def _record_dual_payload_video(
    bench_dir: Path,
    glb: Path | None,
    output: Path,
    preview: Path,
    font_path: str,
) -> tuple[Path, Path]:
    @lru_cache(maxsize=None)
    def get_font(size: int) -> ImageFont.FreeTypeFont:
        return ImageFont.truetype(font_path, size)

    bare_dir = bench_dir / "bare_drone"
    booster_dir = bench_dir / "with_booster"
    df_bare_dob = pd.read_csv(bare_dir / "Case_7_Disturbed_DOB_SE3" / "trajectory.csv")
    df_bare_nom = pd.read_csv(bare_dir / "Case_5_Disturbed_DragFlatSE3" / "trajectory.csv")
    df_boost_dob = pd.read_csv(booster_dir / "Case_7_Disturbed_DOB_SE3" / "trajectory.csv")
    df_boost_nom = pd.read_csv(booster_dir / "Case_5_Disturbed_DragFlatSE3" / "trajectory.csv")

    times = df_boost_dob["t"].to_numpy()
    if len(times) < 2 or np.any(np.diff(times) <= 0):
        raise ValueError("Flight replay requires strictly increasing timestamps.")

    resolved_glb = _resolve_glb(glb)
    mesh_dir = bench_dir / "_meshes"
    bare_model = make_flight_scene(
        bare_dir / "Case_7_Disturbed_DOB_SE3" / "flight.xml",
        glb=resolved_glb,
        mesh_dir=mesh_dir,
    )
    boost_model = make_flight_scene(
        booster_dir / "Case_7_Disturbed_DOB_SE3" / "flight.xml",
        glb=resolved_glb,
        mesh_dir=mesh_dir,
    )
    bare_data = mujoco.MjData(bare_model)
    boost_data = mujoco.MjData(boost_model)
    bare_r = int(bare_model.joint("rocket").qposadr.item())
    boost_r = int(boost_model.joint("rocket").qposadr.item())
    bare_blades_adr = [int(bare_model.joint(f"blade_{i}").qposadr.item()) for i in range(1, 5)]
    boost_blades_adr = [int(boost_model.joint(f"blade_{i}").qposadr.item()) for i in range(1, 5)]

    bare_poses, boost_poses = _pose_array(df_bare_dob), _pose_array(df_boost_dob)
    bare_angles, boost_angles = rotor_angles(df_bare_dob), rotor_angles(df_boost_dob)
    ref_pts = df_boost_dob[["ref_x", "ref_y", "ref_z"]].to_numpy()
    bare_dob_pts = df_bare_dob[["com_x", "com_y", "com_z"]].to_numpy()
    bare_nom_pts = df_bare_nom[["com_x", "com_y", "com_z"]].to_numpy()
    boost_dob_pts = df_boost_dob[["com_x", "com_y", "com_z"]].to_numpy()
    boost_nom_pts = df_boost_nom[["com_x", "com_y", "com_z"]].to_numpy()

    bare_dob_err = df_bare_dob["pos_error_mm"].to_numpy()
    boost_dob_err = df_boost_dob["pos_error_mm"].to_numpy()
    boost_nom_err = df_boost_nom["pos_error_mm"].to_numpy()
    err_hi = max(130.0, float(boost_nom_err.max()) * 1.1)

    bare_cam = camera((0.0, 0.02, 1.42), 5.20, 62, -23)
    boost_cam = camera((0.0, 0.02, 2.02), 5.95, 62, -23)

    n_frames = max(2, round((times[-1] - times[0]) * FPS))
    frame_times = np.linspace(times[0], times[-1], n_frames)
    indices = np.searchsorted(times, frame_times).clip(max=len(times) - 1)
    preview_frame = n_frames // 2

    vp_w, vp_h = 895, 620
    rend_w, rend_h = 1342, 930
    gx, gy, gw, gh = 45, 845, 895, 118
    xs = gx + gw * (times - times[0]) / (times[-1] - times[0])
    track = np.linspace(0, len(times) - 1, min(320, len(times)), dtype=int)

    def err_y(val: float | np.ndarray) -> float | np.ndarray:
        return gy + gh * (err_hi - np.minimum(val, err_hi)) / err_hi

    output.parent.mkdir(parents=True, exist_ok=True)
    command = _ffmpeg_command(output)
    with (
        mujoco.Renderer(bare_model, rend_h, rend_w) as bare_rend,
        mujoco.Renderer(boost_model, rend_h, rend_w) as boost_rend,
        subprocess.Popen(command, stdin=subprocess.PIPE) as encoder,
    ):
        for frame_no, index in enumerate(indices):
            b_row = df_bare_dob.iloc[min(index, len(df_bare_dob) - 1)]
            b_nom = df_bare_nom.iloc[min(index, len(df_bare_nom) - 1)]
            r_row = df_boost_dob.iloc[index]
            r_nom = df_boost_nom.iloc[min(index, len(df_boost_nom) - 1)]

            _set_state(
                bare_model, bare_data, bare_r, bare_blades_adr, bare_poses[index], bare_angles[index]
            )
            _set_state(
                boost_model, boost_data, boost_r, boost_blades_adr, boost_poses[index], boost_angles[index]
            )
            wind_f, _ = wind_wrench(float(r_row.t))
            past = np.append(track[track < index], index)

            canvas = Image.new("RGB", (WIDTH, HEIGHT), PAPER)
            draw = ImageDraw.Draw(canvas)

            def label(x, y, value, size, color=INK, anchor="lt"):
                draw.text((x, y), value, font=get_font(size), fill=color, anchor=anchor)

            label(45, 28, "无塔架四旋翼双构型抗扰对比（横风 + 15% 质量失配）", 44)
            label(1875, 44, "TowerCatch   /   MuJoCo", 27, MUTE, "rt")

            label(45, 107, "不带一级箭体 · 裸四旋翼（4.0 kg）", 26, "#009E73")
            _draw_legend_sample(draw, 635, 120, _REF_HEX, "参考环", get_font(20), dashed=True)
            _draw_legend_sample(draw, 790, 120, "#267AC7", "横风", get_font(20), arrow=True)

            label(980, 107, "带一级箭体 · 携箭组合体（16.0 kg）", 26, "#005596")
            _draw_legend_sample(draw, 1515, 120, "#D55E00", "无补偿", get_font(20))
            _draw_legend_sample(draw, 1675, 120, "#005596", "DOB 实飞", get_font(20))

            for rend, data_obj, cam, dob_pts, nom_pts, has_b, x_vp, c_dob in (
                (
                    bare_rend,
                    bare_data,
                    bare_cam,
                    bare_dob_pts,
                    bare_nom_pts,
                    False,
                    45,
                    (0.0, 0.62, 0.45, 0.96),
                ),
                (
                    boost_rend,
                    boost_data,
                    boost_cam,
                    boost_dob_pts,
                    boost_nom_pts,
                    True,
                    980,
                    (0.0, 0.333, 0.588, 0.96),
                ),
            ):
                rend.update_scene(data_obj, camera=cam)
                _add_ground_projection(rend.scene, ref_pts, _REF_GROUND_RGBA, dashed=True)
                _add_polyline_3d(rend.scene, ref_pts, 0.007, _REF_3D_RGBA, dashed=True)
                if len(past) > 1:
                    _add_polyline_3d(
                        rend.scene,
                        nom_pts[past],
                        0.011,
                        (0.835, 0.369, 0.0, 0.72),
                        emission=0.22,
                        max_points=140,
                    )
                    _add_ground_projection(
                        rend.scene, dob_pts[past], (c_dob[0], c_dob[1], c_dob[2], 0.25)
                    )
                    _add_polyline_3d(rend.scene, dob_pts[past], 0.015, c_dob, emission=0.28, max_points=150)
                _add_wind_arrows(rend.scene, wind_f[:2], has_booster=has_b)
                vp_img = Image.fromarray(rend.render()).resize(
                    (vp_w, vp_h), resample=Image.Resampling.LANCZOS
                )
                canvas.paste(vp_img, (x_vp, 148))
                draw.rectangle((x_vp, 148, x_vp + vp_w, 148 + vp_h), outline="#CBD5D1", width=2)

            label(45, 792, "实时位置误差对比 (mm)", 25, INK)
            _draw_legend_sample(draw, 355, 804, "#D55E00", "携箭无补偿", get_font(20))
            _draw_legend_sample(draw, 540, 804, "#009E73", "裸机 DOB", get_font(20))
            _draw_legend_sample(draw, 715, 804, "#005596", "携箭 DOB", get_font(20))

            draw.line((gx, gy + gh, gx + gw, gy + gh), fill="#CED7D4")
            if len(past) > 1:
                draw.line(list(zip(xs[past], err_y(boost_nom_err[past]))), fill="#D55E00", width=3)
                draw.line(list(zip(xs[past], err_y(bare_dob_err[past]))), fill="#009E73", width=3)
                draw.line(list(zip(xs[past], err_y(boost_dob_err[past]))), fill="#005596", width=4)
            cx = xs[index]
            for val, col in (
                (boost_nom_err[index], "#D55E00"),
                (bare_dob_err[index], "#009E73"),
                (boost_dob_err[index], "#005596"),
            ):
                cy = float(err_y(val))
                draw.ellipse((cx - 5, cy - 5, cx + 5, cy + 5), fill=col)

            label(
                45,
                974,
                f"裸机 DOB {b_row.pos_error_mm:.1f} mm（无补偿 {b_nom.pos_error_mm:.1f}）",
                22,
                "#009E73",
            )
            label(
                940,
                974,
                f"携箭 DOB {r_row.pos_error_mm:.1f} mm（无补偿 {r_nom.pos_error_mm:.1f}）",
                22,
                "#005596",
                "rt",
            )

            _draw_thrust_bar(
                draw,
                980,
                792,
                895,
                float(b_row.max_rotor_N),
                "#009E73",
                f"裸机单桨峰值推力 · 迎风倾角 {b_row.tilt_deg:.2f}° · 竖向外扰 {b_row.est_df_z_N:+.1f} N",
                get_font(22),
            )
            _draw_thrust_bar(
                draw,
                980,
                876,
                895,
                float(r_row.max_rotor_N),
                "#005596",
                f"携箭单桨峰值推力 · 迎风倾角 {r_row.tilt_deg:.2f}° · 竖向外扰 {r_row.est_df_z_N:+.1f} N",
                get_font(22),
            )
            wind_label = (
                f"时变横风估计 ({r_row.est_df_x_N:+.1f}, {r_row.est_df_y_N:+.1f}) N"
                f"  ·  总推力 {r_row.total_thrust_N:.1f} N"
            )
            label(980, 964, wind_label, 22, MUTE)

            label(45, 1018, f"{r_row.t:.2f} s", 31)
            label(195, 1023, "仿真时间", 23, MUTE)
            draw.rounded_rectangle((360, 1032, 1660, 1041), radius=5, fill="#D0D9D5")
            end = 360 + 1300 * (r_row.t - times[0]) / (times[-1] - times[0])
            draw.rounded_rectangle((360, 1032, end, 1041), radius=5, fill=TEAL)
            label(1875, 1022, "1.0× 实时", 24, MUTE, "rt")

            encoder.stdin.write(canvas.tobytes())
            if frame_no == preview_frame:
                canvas.save(preview)
        encoder.stdin.close()
        if encoder.wait():
            raise RuntimeError("FFmpeg failed to encode the dual-payload flight benchmark replay.")

    return output, preview


def _record_single_payload_video(
    bench_dir: Path,
    glb: Path | None,
    output: Path,
    preview: Path,
    font_path: str,
) -> tuple[Path, Path]:
    @lru_cache(maxsize=None)
    def get_font(size: int) -> ImageFont.FreeTypeFont:
        return ImageFont.truetype(font_path, size)

    dob_dir = bench_dir / "Case_7_Disturbed_DOB_SE3"
    nom_dir = bench_dir / "Case_5_Disturbed_DragFlatSE3"
    df_dob = pd.read_csv(dob_dir / "trajectory.csv")
    df_nom = pd.read_csv(nom_dir / "trajectory.csv")
    xml_path = dob_dir / "flight.xml"
    has_booster = _xml_has_booster(xml_path)

    times = df_dob["t"].to_numpy()
    if len(times) < 2 or np.any(np.diff(times) <= 0):
        raise ValueError("Flight replay requires strictly increasing timestamps.")

    model = make_flight_scene(xml_path, glb=_resolve_glb(glb), mesh_dir=bench_dir / "_meshes")
    data = mujoco.MjData(model)
    rocket_adr = int(model.joint("rocket").qposadr.item())
    blade_adrs = [int(model.joint(f"blade_{i}").qposadr.item()) for i in range(1, 5)]

    poses = _pose_array(df_dob)
    blades = rotor_angles(df_dob)
    ref_pts = df_dob[["ref_x", "ref_y", "ref_z"]].to_numpy()
    dob_pts = df_dob[["com_x", "com_y", "com_z"]].to_numpy()
    nom_pts = df_nom[["com_x", "com_y", "com_z"]].to_numpy()

    dob_err = df_dob["pos_error_mm"].to_numpy()
    nom_err = df_nom["pos_error_mm"].to_numpy()
    err_hi = max(125.0, float(nom_err.max()) * 1.12, float(dob_err.max()) * 1.12)

    n_frames = max(2, round((times[-1] - times[0]) * FPS))
    frame_times = np.linspace(times[0], times[-1], n_frames)
    indices = np.searchsorted(times, frame_times).clip(max=len(times) - 1)
    preview_frame = n_frames // 2

    main_cam = (
        camera((0.0, 0.02, 2.02), 5.95, 62, -23)
        if has_booster
        else camera((0.0, 0.02, 1.42), 5.15, 62, -23)
    )
    detail_cam = camera((0.0, 0.0, 2.5), 3.45 if has_booster else 2.25, 70, -24)

    gx, gy, gw, gh = 1188, 690, 687, 108
    xs = gx + gw * (times - times[0]) / (times[-1] - times[0])
    track = np.linspace(0, len(df_dob) - 1, min(320, len(df_dob)), dtype=int)

    def err_y(val: float | np.ndarray) -> float | np.ndarray:
        return gy + gh * (err_hi - val) / err_hi

    cfg_title = "携一级箭体 16.0 kg" if has_booster else "裸四旋翼 4.0 kg"
    truth_label = "真实质量失配 -17.7 N" if has_booster else "真实质量失配 -5.9 N"
    output.parent.mkdir(parents=True, exist_ok=True)
    command = _ffmpeg_command(output)
    with (
        mujoco.Renderer(model, HEIGHT, WIDTH) as renderer,
        subprocess.Popen(command, stdin=subprocess.PIPE) as encoder,
    ):
        for frame_no, index in enumerate(indices):
            row = df_dob.iloc[index]
            nom_row = df_nom.iloc[min(index, len(df_nom) - 1)]
            _set_state(model, data, rocket_adr, blade_adrs, poses[index], blades[index])
            wind_f, _ = wind_wrench(float(row.t))
            past = np.append(track[track < index], index)

            canvas = Image.new("RGB", (WIDTH, HEIGHT), PAPER)
            draw = ImageDraw.Draw(canvas)

            def label(x, y, value, size, color=INK, anchor="lt"):
                draw.text((x, y), value, font=get_font(size), fill=color, anchor=anchor)

            label(45, 36, f"无塔架四旋翼抗扰对比（{cfg_title}）", 48)
            label(1875, 56, "TowerCatch   /   MuJoCo", 29, MUTE, "rt")

            label(45, 131, "受扰三维 8 字全景", 29, MUTE)
            _draw_legend_sample(draw, 440, 146, _REF_HEX, "参考环", get_font(22), dashed=True)
            _draw_legend_sample(draw, 585, 146, "#D55E00", "无补偿", get_font(22))
            _draw_legend_sample(draw, 735, 146, "#005596", "DOB 实飞", get_font(22))
            _draw_legend_sample(draw, 915, 146, "#267AC7", "横风", get_font(22), arrow=True)

            rot_mat = data.xmat[model.body("rocket").id].reshape(3, 3)
            tilt_deg = float(np.rad2deg(np.arccos(np.clip(rot_mat[2, 2], -1.0, 1.0))))
            label(1188, 131, "飞行器动态跟拍", 29, MUTE)
            label(1875, 132, f"倾角  {tilt_deg:.2f}°", 26, MUTE, "rt")

            renderer.update_scene(data, camera=main_cam)
            _add_ground_projection(renderer.scene, ref_pts, _REF_GROUND_RGBA, dashed=True)
            _add_polyline_3d(renderer.scene, ref_pts, 0.007, _REF_3D_RGBA, dashed=True)
            if len(past) > 1:
                _add_polyline_3d(
                    renderer.scene,
                    nom_pts[past],
                    0.011,
                    (0.835, 0.369, 0.0, 0.72),
                    emission=0.22,
                    max_points=140,
                )
                _add_ground_projection(renderer.scene, dob_pts[past], (0.0, 0.333, 0.588, 0.25))
                _add_polyline_3d(
                    renderer.scene,
                    dob_pts[past],
                    0.015,
                    (0.0, 0.333, 0.588, 0.96),
                    emission=0.28,
                    max_points=150,
                )
            _add_wind_arrows(renderer.scene, wind_f[:2], has_booster=has_booster)
            view = Image.fromarray(renderer.render())
            canvas.paste(
                ImageOps.fit(view, (1095, 780), method=Image.Resampling.LANCZOS), (45, 180)
            )

            z_off = 0.15 if has_booster else 0.0
            detail_cam.lookat[:] = poses[index, :3] + np.array([0.0, 0.0, z_off])
            renderer.update_scene(data, camera=detail_cam)
            detail_view = Image.fromarray(renderer.render())
            canvas.paste(
                ImageOps.fit(detail_view, (687, 384), method=Image.Resampling.LANCZOS),
                (1188, 180),
            )

            label(1188, 586, "动量扰动观测 SE(3)", 36, "#005596")
            label(1875, 594, f"总推力  {row.total_thrust_N:.1f} N", 29, INK, "rt")
            label(1188, 650, "质心位置跟踪误差 (mm)", 25, MUTE)
            _draw_legend_sample(draw, 1545, 663, "#D55E00", "无补偿", get_font(22))
            _draw_legend_sample(draw, 1715, 663, "#005596", "DOB", get_font(22))

            draw.line((gx, gy + gh, gx + gw, gy + gh), fill="#CED7D4")
            if len(past) > 1:
                draw.line(list(zip(xs[past], err_y(nom_err[past]))), fill="#D55E00", width=3)
                draw.line(list(zip(xs[past], err_y(dob_err[past]))), fill="#005596", width=4)
            cx = xs[index]
            cy_nom = float(err_y(nom_err[index]))
            cy_dob = float(err_y(dob_err[index]))
            draw.ellipse((cx - 5, cy_nom - 5, cx + 5, cy_nom + 5), fill="#D55E00")
            draw.ellipse((cx - 6, cy_dob - 6, cx + 6, cy_dob + 6), fill="#005596")

            label(1188, 816, f"DOB 误差 {row.pos_error_mm:.1f} mm", 27, "#005596")
            label(1875, 816, f"无补偿 {nom_row.pos_error_mm:.1f} mm", 27, "#D55E00", "rt")
            draw.line((1188, 864, 1875, 864), fill="#CED7D4")
            label(1188, 882, f"在线外扰估计（{truth_label}）", 25, MUTE)
            label(
                1188,
                924,
                f"水平风扰 ({row.est_df_x_N:+.1f}, {row.est_df_y_N:+.1f}) N",
                27,
            )
            label(1875, 924, f"竖向 {row.est_df_z_N:+.1f} N", 27, INK, "rt")

            label(45, 1001, f"{row.t:.2f} s", 33)
            label(204, 1007, "仿真时间", 24, MUTE)
            draw.rounded_rectangle((383, 1017, 1653, 1026), radius=5, fill="#D0D9D5")
            end = 383 + 1270 * (row.t - times[0]) / (times[-1] - times[0])
            draw.rounded_rectangle((383, 1017, end, 1026), radius=5, fill=TEAL)
            label(1875, 1005, "1.0× 实时", 26, MUTE, "rt")

            encoder.stdin.write(canvas.tobytes())
            if frame_no == preview_frame:
                canvas.save(preview)
        encoder.stdin.close()
        if encoder.wait():
            raise RuntimeError("FFmpeg failed to encode the flight benchmark replay.")

    return output, preview


def record_flight_benchmark(
    bench_dir: Path,
    glb: Path | None,
    output: Path,
    font: str | None = None,
) -> tuple[Path, Path]:
    """Record 1080p flight benchmark replay (dual-payload side-by-side or single-payload)."""
    _ensure_ffmpeg()
    bench_dir, output = Path(bench_dir), Path(output)
    preview = output.with_name("preview.png")
    font_path = cjk_font(font)
    bare_dir = bench_dir / "bare_drone"
    booster_dir = bench_dir / "with_booster"
    if bare_dir.is_dir() and booster_dir.is_dir():
        return _record_dual_payload_video(bench_dir, glb, output, preview, font_path)
    return _record_single_payload_video(bench_dir, glb, output, preview, font_path)
