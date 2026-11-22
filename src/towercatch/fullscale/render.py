"""Cross-platform MuJoCo 4.0 offscreen rendering, storyboard composition, and GIF export.

Keeps ``imageio`` lazily imported so core physics simulations run without the optional
``media`` extra installed. Does not hardcode Linux ``MUJOCO_GL=egl`` on Windows.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .guidance import Rocket6DOFParams, quat_to_rotmat, thrust_vec_to_quat
from .resources import resolved_scene_xml

MEDIA_INSTALL_HINT = "uv sync --extra media"


def _require_imageio():
    try:
        import imageio.v2 as imageio
    except ModuleNotFoundError as exc:
        raise ModuleNotFoundError(
            f"GIF export requires optional extra 'media' (imageio). Install with: `{MEDIA_INSTALL_HINT}`",
            name=exc.name or "imageio",
        ) from exc
    return imageio


def load_caption_font(
    size_px: int = 20, font_path: str | None = None
) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    """Load a crisp bold sans-serif TrueType font across Windows, Linux, and macOS."""
    candidates: list[str] = []
    if font_path:
        candidates.append(font_path)
    candidates.extend(
        [
            "C:/Windows/Fonts/arialbd.ttf",
            "C:/Windows/Fonts/segoeuib.ttf",
            "C:/Windows/Fonts/msyhbd.ttc",
            "C:/Windows/Fonts/msyh.ttc",
            "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf",
            "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
            "/System/Library/Fonts/Helvetica.ttc",
        ]
    )
    for fp in candidates:
        if Path(fp).is_file():
            try:
                return ImageFont.truetype(fp, size=size_px)
            except OSError:
                continue
    return ImageFont.load_default()


class RaptorVisualRig:
    """Caches visual-only MuJoCo IDs to sync live 3-engine TVC gimbal, Mach plume, and light."""

    def __init__(self, model: mujoco.MjModel):
        self.model = model
        self.g_plume_mid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "raptor_plume")
        self.g_plume_core = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "plume_core")
        self.g_plume_outer = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "plume_outer")
        self.g_mach = [
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"plume_mach_{i}") for i in range(3)
        ]
        self.g_rc = [
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"raptor_center_{i}") for i in range(3)
        ]
        self.g_rglow = [
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"raptor_glow_{i}") for i in range(3)
        ]
        self.l_plume = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_LIGHT, "plume_light")
        self.rc_pivots = [model.geom_pos[gid].copy() if gid >= 0 else np.zeros(3) for gid in self.g_rc]

    def sync(self, data: mujoco.MjData, t_now: float, T_vec: np.ndarray, T_max: float) -> None:
        """Update visual-only nozzle gimbal, concentric methalox plume, Mach diamonds, and light."""
        model = self.model
        T_mag_now = float(np.linalg.norm(T_vec))
        p_frac = min(1.0, T_mag_now / (0.62 * T_max))
        active = p_frac > 0.018
        q_tvc = thrust_vec_to_quat(T_vec) if T_mag_now > 1e3 else np.array([1.0, 0.0, 0.0, 0.0])
        R_tvc = quat_to_rotmat(q_tvc)
        u_jet = -R_tvc[:, 2]
        p_exit = np.array([0.0, 0.0, -27.65], dtype=float)
        flicker = 1.0 + 0.04 * math.sin(92.0 * t_now) + 0.025 * math.cos(147.0 * t_now)

        for idx, gid in enumerate(self.g_rc):
            if gid >= 0:
                model.geom_quat[gid] = q_tvc
            glow_id = self.g_rglow[idx]
            if glow_id >= 0:
                model.geom_pos[glow_id] = self.rc_pivots[idx] + R_tvc @ np.array([0.0, 0.0, -1.42])
                a_glow = min(1.0, 1.25 * p_frac) if active else 0.0
                model.geom_rgba[glow_id] = np.array([1.00, 0.76, 0.34, a_glow])

        layers = [
            (
                self.g_plume_core,
                4.5 + 13.5 * p_frac,
                0.55 + 0.62 * p_frac,
                0.0,
                (0.72, 0.88, 1.00),
                0.94 * min(1.0, 1.25 * p_frac),
            ),
            (
                self.g_plume_mid,
                6.5 + 20.5 * p_frac,
                0.95 + 1.02 * p_frac,
                0.6,
                (1.00, 0.55, 0.12),
                0.60 * p_frac,
            ),
            (
                self.g_plume_outer,
                8.5 + 26.5 * p_frac,
                1.45 + 1.42 * p_frac,
                1.2,
                (0.98, 0.32, 0.06),
                0.28 * p_frac,
            ),
        ]
        for gid, length, rad, offset, rgb, alpha in layers:
            if gid >= 0:
                L = length * flicker
                model.geom_pos[gid] = p_exit + (0.5 * L + offset) * u_jet
                model.geom_quat[gid] = q_tvc
                model.geom_size[gid, 0] = rad
                model.geom_size[gid, 1] = 0.5 * L
                model.geom_rgba[gid] = np.array([rgb[0], rgb[1], rgb[2], alpha if active else 0.0])

        for k, gid in enumerate(self.g_mach):
            if gid >= 0:
                dist = (2.3 + k * (3.2 + 2.2 * p_frac)) * flicker
                rk = max(0.25, (0.92 - 0.16 * k) * (0.45 + 0.55 * p_frac))
                model.geom_pos[gid] = p_exit + dist * u_jet
                model.geom_quat[gid] = q_tvc
                model.geom_size[gid] = np.array([rk, rk, 1.65 * rk])
                a_mach = (0.92 - 0.16 * k) * min(1.0, 1.2 * p_frac) if active else 0.0
                model.geom_rgba[gid] = np.array([1.00, 0.96, 0.84, a_mach])

        if self.l_plume >= 0:
            model.light_pos[self.l_plume] = p_exit + 4.2 * u_jet
            glow_i = (p_frac ** 0.85) if active else 0.0
            model.light_diffuse[self.l_plume] = np.array([1.15, 0.65, 0.22]) * glow_i
            model.light_specular[self.l_plume] = np.array([0.85, 0.52, 0.20]) * glow_i

        mujoco.mj_kinematics(model, data)


def try_create_renderer(
    model: mujoco.MjModel,
    width: int,
    height: int,
    require_render: bool = False,
) -> Tuple[Optional[mujoco.Renderer], str, Optional[str]]:
    """Create a MuJoCo offscreen Renderer; fail loudly if ``require_render`` else degrade cleanly."""
    try:
        renderer = mujoco.Renderer(model, height=height, width=width)
        return renderer, "ok", None
    except Exception as exc:
        if require_render:
            raise RuntimeError(f"MuJoCo offscreen renderer initialization failed: {exc}") from exc
        return None, "unavailable", str(exc)


def select_replay_camera(
    r_pin_z: float,
    latched: bool,
    t: float,
    latch_time: Optional[float],
) -> str:
    """Choose the broadcast camera angle for the current phase of the 6-DOF catch."""
    if r_pin_z > 180.0:
        return "cam_overview"
    if not latched and r_pin_z > 122.0:
        return "cam_catch_closeup"
    if not latched or (latch_time is not None and (t - latch_time) < 1.6):
        return "cam_hero_low"
    return "cam_front_slot"


def compose_storyboard(
    storyboard_frames: Dict[str, Tuple[Optional[np.ndarray], str]],
    output_path: Path,
    width: int,
    height: int,
    font_path: str | None = None,
) -> Optional[Path]:
    """Compose a 2x2 publication-grade storyboard image from four captured phase frames."""
    keys = ("p1_approach", "p2_funnel", "p3_contact", "p4_settled")
    valid = [
        storyboard_frames[k] for k in keys if k in storyboard_frames and storyboard_frames[k][0] is not None
    ]
    if len(valid) != 4:
        return None

    out = Path(output_path).resolve()
    out.parent.mkdir(parents=True, exist_ok=True)
    pad, title_h = 24, 46
    canvas = Image.new("RGB", (2 * width + 3 * pad, 2 * (height + title_h) + 3 * pad), (255, 255, 255))
    draw = ImageDraw.Draw(canvas)
    font_cap = load_caption_font(size_px=20, font_path=font_path)
    positions = [
        (pad, pad),
        (2 * pad + width, pad),
        (pad, 2 * pad + height + title_h),
        (2 * pad + width, 2 * pad + height + title_h),
    ]
    for (img_arr, caption), (px, py) in zip(valid, positions):
        draw.text((px + 4, py + 11), caption, fill=(15, 23, 42), font=font_cap)
        canvas.paste(Image.fromarray(img_arr), (px, py + title_h))
        draw.rectangle(
            [px, py + title_h, px + width - 1, py + title_h + height - 1],
            outline=(203, 213, 225),
            width=1,
        )
    canvas.save(out)
    return out


def save_animation_gif(
    frames: Sequence[np.ndarray],
    output_path: Path,
    resize: Tuple[int, int] = (640, 360),
    fps: int = 9,
) -> Optional[Path]:
    """Encode a sequence of RGB frames as a looping animated GIF using optional ``imageio``."""
    if not frames:
        return None
    imageio = _require_imageio()
    out = Path(output_path).resolve()
    out.parent.mkdir(parents=True, exist_ok=True)
    small_frames = [
        np.asarray(Image.fromarray(fr).resize(resize, Image.Resampling.BILINEAR))
        for fr in frames
    ]
    duration_ms = round(1000.0 / max(int(fps), 1))
    imageio.mimsave(out, small_frames, duration=duration_ms, loop=0)
    return out


def render_run_artifacts(
    run_dir: Path,
    out_dir: Optional[Path] = None,
    *,
    width: int = 960,
    height: int = 540,
    require_render: bool = False,
    make_gif: bool = True,
    scene_xml: Optional[Path] = None,
    font_path: Optional[str] = None,
) -> Dict[str, Any]:
    """Replay a persisted 6-DOF trajectory (``catch_trajectory.npz``) to render storyboard & GIF."""
    src_dir = Path(run_dir).resolve()
    dst_dir = Path(out_dir).resolve() if out_dir is not None else src_dir
    dst_dir.mkdir(parents=True, exist_ok=True)

    traj_path = src_dir / "catch_trajectory.npz"
    summary_path = src_dir / "mujoco_6dof_summary.json"
    if not traj_path.is_file():
        raise FileNotFoundError(
            f"Missing persisted catch trajectory: {traj_path}. Run `towercatch fullscale-6dof` first."
        )

    summary = json.loads(summary_path.read_text(encoding="utf-8")) if summary_path.is_file() else {}
    mj_meta = summary.get("mujoco_6dof_catch", {})
    latch_time = mj_meta.get("latch_time_s")
    p_defaults = Rocket6DOFParams()
    T_max = float(summary.get("params", {}).get("T_max", p_defaults.T_max))

    with np.load(traj_path, allow_pickle=False) as traj:
        t_arr = traj["t"].copy()
        r_com = traj["r_com"].copy()
        q_cur = traj["q"].copy()
        r_pin = traj["r_pin"].copy()
        arm_left_deg = traj["arm_left_deg"].copy()
        arm_right_deg = traj["arm_right_deg"].copy()
        rail_left_stroke = traj["rail_left_stroke_m"].copy()
        rail_right_stroke = traj["rail_right_stroke_m"].copy()
        T_B_arr = traj["T_B"].copy()
        latched_arr = traj["latched"].copy()

    if make_gif:
        _require_imageio()

    with resolved_scene_xml(scene_xml) as xml_path:
        model = mujoco.MjModel.from_xml_path(str(xml_path))
        data = mujoco.MjData(model)
        rig = RaptorVisualRig(model)

        j_free = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "booster_free")
        j_arm_l = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "arm_left_hinge")
        j_arm_r = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "arm_right_hinge")
        j_rail_l = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "rail_left_slide")
        j_rail_r = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "rail_right_slide")

        qpos_free = model.jnt_qposadr[j_free]
        qpos_arm_l = model.jnt_qposadr[j_arm_l]
        qpos_arm_r = model.jnt_qposadr[j_arm_r]
        qpos_rail_l = model.jnt_qposadr[j_rail_l]
        qpos_rail_r = model.jnt_qposadr[j_rail_r]

        renderer, status, err = try_create_renderer(model, width, height, require_render=require_render)
        if renderer is None:
            return {
                "render_status": status,
                "render_error": err,
                "storyboard_path": None,
                "gif_path": None,
                "gif_frame_count": 0,
            }

        gif_frames: List[np.ndarray] = []
        storyboard_frames: Dict[str, Tuple[Optional[np.ndarray], str]] = {}

        def _apply_and_render(idx: int, cam_name: str) -> np.ndarray:
            data.qpos[qpos_free : qpos_free + 3] = r_com[idx]
            data.qpos[qpos_free + 3 : qpos_free + 7] = q_cur[idx]
            data.qpos[qpos_arm_l] = math.radians(float(arm_left_deg[idx]))
            data.qpos[qpos_arm_r] = math.radians(float(arm_right_deg[idx]))
            data.qpos[qpos_rail_l] = -float(rail_left_stroke[idx])
            data.qpos[qpos_rail_r] = -float(rail_right_stroke[idx])
            rig.sync(data, float(t_arr[idx]), T_B_arr[idx], T_max)
            renderer.update_scene(data, camera=cam_name)
            return renderer.render().copy()

        try:
            # History is recorded at 50 Hz (every 4 steps of 200 Hz sim); sample every 11 frames (~4.5 Hz)
            gif_stride = 11
            for idx in range(len(t_arr)):
                t = float(t_arr[idx])
                z_pin = float(r_pin[idx, 2])
                is_latched = bool(latched_arr[idx])

                if make_gif and idx % gif_stride == 0:
                    cam = select_replay_camera(z_pin, is_latched, t, latch_time)
                    gif_frames.append(_apply_and_render(idx, cam))

                if "p1_approach" not in storyboard_frames and z_pin <= 235.0:
                    storyboard_frames["p1_approach"] = (
                        _apply_and_render(idx, "cam_overview"),
                        f"(a) t = {t:.1f} s | Starbase Pad B Wide View: 6-DoF SCvx Braking "
                        f"(z_pin = {z_pin:.0f} m)",
                    )
                if "p2_funnel" not in storyboard_frames and z_pin <= 146.0:
                    storyboard_frames["p2_funnel"] = (
                        _apply_and_render(idx, "cam_catch_closeup"),
                        f"(b) t = {t:.1f} s | Open-Truss Chopsticks Funnel Closing (z_pin = {z_pin:.1f} m)",
                    )
                if "p3_contact" not in storyboard_frames and is_latched:
                    storyboard_frames["p3_contact"] = (
                        _apply_and_render(idx, "cam_hero_low"),
                        f"(c) t = {t:.2f} s | Dual-Pin Rail Contact, 33-Raptor Plume & Cutoff Trigger",
                    )
                if (
                    "p4_settled" not in storyboard_frames
                    and is_latched
                    and latch_time is not None
                    and (t - float(latch_time)) >= 2.8
                ):
                    stroke_cm = max(float(rail_left_stroke[idx]), float(rail_right_stroke[idx])) * 100.0
                    storyboard_frames["p4_settled"] = (
                        _apply_and_render(idx, "cam_front_slot"),
                        f"(d) t = {t:.1f} s | Waffle Grid Fins & Pins Settled on Hydraulic Rails "
                        f"({stroke_cm:.1f} cm)",
                    )
        finally:
            renderer.close()

    storyboard_path = compose_storyboard(
        storyboard_frames,
        dst_dir / "mujoco_6dof_catch_storyboard.png",
        width=width,
        height=height,
        font_path=font_path,
    )
    gif_path = (
        save_animation_gif(gif_frames, dst_dir / "mujoco_6dof_catch_animation.gif")
        if make_gif and gif_frames
        else None
    )
    return {
        "render_status": "ok",
        "render_error": None,
        "storyboard_path": str(storyboard_path) if storyboard_path else None,
        "gif_path": str(gif_path) if gif_path else None,
        "gif_frame_count": len(gif_frames),
    }
