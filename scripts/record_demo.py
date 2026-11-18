"""Record a two-camera CAD replay of the measured MuJoCo pin-and-rail catch.

From the project root run:
    uv run python scripts/simulate_cad_catch.py
    uv run python scripts/record_demo.py

FFmpeg and a Chinese font are required. The CAD source is the project's seated
assembly export (cad/exports/TowerCatch_parallel.glb).
"""

from __future__ import annotations

import argparse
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

from export_demo_meshes import export_demo_meshes

ROOT = Path(__file__).resolve().parents[1]
WIDTH, HEIGHT, FPS = 1920, 1080, 30
SPEED = 0.5
INK, MUTE, TEAL, PAPER = "#182F3A", "#506771", "#007D78", "#F5F5F0"
PHASES = {
    "approach": "助推器接近", "closing": "双臂向内闭合", "descent": "捕获脚下降",
    "seating": "捕获脚落座", "transfer": "吊绳逐步卸载", "hold": "双轨承载保持",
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
    <headlight ambient="0.40 0.42 0.46" diffuse="0.36 0.36 0.38" specular="0.16 0.16 0.16"/>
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


def cjk_font(requested):
    candidates = [requested, "C:/Windows/Fonts/msyh.ttc", "/System/Library/Fonts/PingFang.ttc",
                  "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"]
    for path in candidates:
        if path and Path(path).is_file():
            return str(path)
    raise RuntimeError("Please specify a Chinese font using --font.")


def concrete_texture():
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


def make_scene(meshes, physics_xml, add_visuals=None):
    root = ET.fromstring(PRESENTATION_SCENE)
    assets, world = root.find("asset"), root.find("worldbody")
    bodies = {"tower": world, "carriage": world}
    physics = ET.parse(physics_xml)
    for side in ("left", "right"):
        source = physics.find(f"./worldbody/body[@name='arm_{side}']")
        if source is None or source.find("joint") is None:
            raise ValueError(f"Missing {side} hinge in {physics_xml}")
        body = ET.SubElement(world, "body", name=side, pos=source.attrib["pos"])
        ET.SubElement(body, "joint", name=side, axis=source.find("joint").attrib["axis"])
        ET.SubElement(body, "inertial", pos="0 0 0", mass="1", diaginertia="1 1 1")
        bodies[side] = body
    bodies["rocket"] = ET.SubElement(world, "body", name="rocket")
    ET.SubElement(bodies["rocket"], "freejoint", name="rocket")
    ET.SubElement(bodies["rocket"], "inertial", pos="0 0 0", mass="1", diaginertia="1 1 1")
    if add_visuals is not None:
        add_visuals(bodies["rocket"], physics)
    for i, mesh in enumerate(meshes):
        name = f"cad_{i}"
        ET.SubElement(assets, "mesh", name=name, file=mesh["file"], inertia="shell")
        rgba = " ".join(f"{channel:.5f}" for channel in (*mesh["rgb"], 1))
        ET.SubElement(bodies[mesh["body"]], "geom", type="mesh", mesh=name, rgba=rgba,
                      contype="0", conaffinity="0", density="0")
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"),
                                         assets={"concrete.png": concrete_texture()})


def camera(target, distance, azimuth, elevation):
    cam = mujoco.MjvCamera()
    cam.lookat[:] = target
    cam.distance, cam.azimuth, cam.elevation = distance, azimuth, elevation
    return cam


def record(meshes, rows, physics_xml, output, font_path):
    @lru_cache(maxsize=None)
    def font(size):
        return ImageFont.truetype(font_path, size)

    model = make_scene(meshes, physics_xml)
    data = mujoco.MjData(model)
    addr = [model.joint(name).qposadr.item() for name in ("left", "right", "rocket")]
    main = camera((0.40, 0, 1.84), 5.30, 127, -7)
    detail = camera((1.26, 0, 2.79), 0.87, 176, -5)
    times = rows.t.to_numpy()
    if np.any(np.diff(times) <= 0):
        raise ValueError("Trajectory timestamps must increase strictly.")
    n_frames = max(2, round((times[-1] - times[0]) * FPS / SPEED))
    frame_times = np.linspace(times[0], times[-1], n_frames)
    indices = np.searchsorted(times, frame_times).clip(max=len(times) - 1)
    output.parent.mkdir(parents=True, exist_ok=True)
    command = ["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-f", "rawvideo",
               "-pix_fmt", "rgb24", "-s", f"{WIDTH}x{HEIGHT}", "-r", str(FPS), "-i", "-",
               "-an", "-c:v", "libx264", "-crf", "17", "-preset", "fast", "-pix_fmt",
               "yuv420p", "-movflags", "+faststart", str(output)]
    with (mujoco.Renderer(model, HEIGHT, WIDTH) as renderer,
          subprocess.Popen(command, stdin=subprocess.PIPE) as encoder):
        for index in indices:
            row = rows.iloc[index]
            data.qpos[addr[0]], data.qpos[addr[1]] = row.q_l, row.q_r
            data.qpos[addr[2]:addr[2] + 7] = (
                row.rocket_x, row.rocket_y, row.rocket_z,
                row.rocket_qw, row.rocket_qx, row.rocket_qy, row.rocket_qz)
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
            label(1165, 612, PHASES[row.phase], 45, TEAL)
            draw.text((1864, 633), "世界系 · 向上为正", font=font(24), fill=MUTE, anchor="rt")
            readouts = [("左轨 F", row.support_l_N), ("右轨 F", row.support_r_N),
                        ("吊绳张力", row.hoist_T)]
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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trajectory", type=Path, default=ROOT / "outputs/cad_demo/trajectory.csv")
    parser.add_argument("--glb", type=Path, default=ROOT / "cad/exports/TowerCatch_parallel.glb")
    parser.add_argument("--output", type=Path, default=ROOT / "assets/demo/towercatch.mp4")
    parser.add_argument("--font")
    args = parser.parse_args()
    if shutil.which("ffmpeg") is None:
        parser.error("FFmpeg is required on PATH.")
    font_path = cjk_font(args.font)
    rows = pd.read_csv(args.trajectory)
    meshes = export_demo_meshes(args.glb, ROOT / "outputs/cad_demo/meshes")
    record(meshes, rows, args.trajectory.with_name("catch.xml"), args.output, font_path)
    preview = args.trajectory.with_name("preview.png")
    subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-sseof", str(-1 / FPS), "-i", str(args.output),
                    "-frames:v", "1", str(preview)], check=True)
    print(f"{args.output}\n{preview}")


if __name__ == "__main__":
    main()
