"""Replay the rigid drone / booster capture recorded by simulate_drone_catch.py.

uv run python scripts/record_drone_demo.py
"""

from __future__ import annotations

import argparse
from functools import lru_cache
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import pandas as pd
from PIL import Image, ImageDraw, ImageFont, ImageOps

from export_demo_meshes import export_demo_meshes
from record_demo import ROOT, PAPER, INK, MUTE, TEAL, WIDTH, HEIGHT, FPS, make_scene, camera, cjk_font

REFERENCE = "#BF712B"
PHASES = {
    "approach": "从塔外飞近",
    "hover": "捕获区上方悬停",
    "closing": "双臂闭合",
    "descent": "对准后竖直缓降",
    "seating": "捕获脚落座",
    "transfer": "旋翼卸载",
    "hold": "双轨承载",
}


def add_airframe(rocket, physics):
    """Visual airframe anchored to the physics model's fixed frame and thrust sites."""
    source = physics.find(".//body[@name='drone']")
    if source is None:
        raise ValueError("The flight XML must contain the rigidly mounted drone body.")
    drone = ET.SubElement(rocket, "body", name="airframe", pos=source.attrib["pos"])
    graphite, steel = ".13 .18 .20 1", ".44 .49 .49 1"
    ochre, blade = ".94 .48 .08 1", ".10 .13 .15 1"

    def geom(parent, kind, color, **attrs):
        ET.SubElement(
            parent, "geom", type=kind, rgba=color, contype="0", conaffinity="0", density="0", **attrs
        )

    # A flange rests on the 1.0 m CAD crown. Four triangular struts support the deck.
    geom(rocket, "cylinder", graphite, pos="0 0 1.009", size=".121 .009")
    geom(rocket, "cylinder", steel, pos="0 0 1.019", size=".104 .004")
    for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
        start = f"{sx * 0.076} {sy * 0.076} 1.019"
        end = f"{sx * 0.045} {sy * 0.045} 1.109"
        geom(rocket, "capsule", steel, fromto=start + " " + end, size=".011")
        geom(rocket, "cylinder", ochre, pos=f"{sx * 0.076} {sy * 0.076} 1.025", size=".012 .005")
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
        geom(drone, "capsule", graphite, fromto=boom.attrib["fromto"], size=boom.attrib["size"])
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
            geom(rotor, "ellipsoid", ochre, pos=f"{sign * .92 * radius} {sign * .044 * radius} 0",
                 size=f"{.08 * radius} {.085 * radius} .0042")
        geom(rotor, "cylinder", steel, pos="0 0 .003", size=".015 .007")


def rotor_angles(rows):
    # Illustrative angular speed scales with sqrt(thrust). Stop the blades at zero thrust.
    thrust = rows[[f"rotor_{i}_N" for i in range(1, 5)]].to_numpy()
    omega = 3.4 * np.sqrt(np.maximum(0.0, thrust)) * [1, -1, 1, -1]
    dt = np.diff(rows.t.to_numpy())[:, None]
    integrated = np.cumsum(0.5 * (omega[1:] + omega[:-1]) * dt, axis=0)
    return np.vstack((np.zeros(4), integrated)) + [0, 0.8, 2, 0.6]


def project(world, scene, fovy, width, height):
    """Project a world point into the displayed perspective view."""
    cams = scene.camera
    origin = (cams[0].pos + cams[1].pos) / 2
    forward, up = cams[0].forward, cams[0].up
    delta = world - origin
    scale = 0.5 * height / (np.tan(np.deg2rad(fovy) / 2) * (delta @ forward))
    return width / 2 + scale * (delta @ np.cross(forward, up)), height / 2 - scale * (delta @ up)


def record(rows, physics, meshes, output, preview, font_path):
    @lru_cache(maxsize=None)
    def font(size):
        return ImageFont.truetype(font_path, size)

    times = rows.t.to_numpy()
    if len(times) < 2 or np.any(np.diff(times) <= 0):
        raise ValueError("The replay requires strictly increasing flight timestamps.")
    model = make_scene(meshes, physics, add_airframe)
    model.vis.quality.shadowsize = 3072
    data = mujoco.MjData(model)
    joints = [model.joint(name).qposadr.item() for name in ("left", "right", "rocket")]
    props = [model.joint(f"blade_{i}").qposadr.item() for i in range(1, 5)]
    source = ET.parse(physics)
    feet = []
    for side in ("left", "right"):
        foot = source.find(f".//geom[@name='foot_{side}']")
        center = np.fromstring(foot.attrib["pos"], sep=" ")
        center[2] -= np.fromstring(foot.attrib["size"], sep=" ")[1]
        feet.append(center)
    angles = rotor_angles(rows)
    rail_arm = source.find(".//body[@name='arm_left']")
    rail = rail_arm.find("site[@name='rail_frame_left']")
    rail_z = sum(float(part.attrib["pos"].split()[2]) for part in (rail_arm, rail))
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
    command = [
        "ffmpeg",
        "-y",
        "-v",
        "error",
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
            mujoco.mj_forward(model, data)
            canvas = Image.new("RGB", (WIDTH, HEIGHT), PAPER)
            draw = ImageDraw.Draw(canvas)

            def label(x, y, value, size, color=INK, anchor="lt"):
                draw.text((x, y), value, font=font(size), fill=color, anchor=anchor)

            label(45, 36, "四旋翼携带一级箭体", 51)
            label(1875, 56, "TowerCatch   /   MuJoCo", 29, MUTE, "rt")
            booster = data.body("rocket")
            foot_world = np.asarray(feet) @ booster.xmat.reshape(3, 3).T + booster.xpos
            clearance = foot_world[:, 2].min() - rail_z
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
            close_target = np.r_[capture_xy, rail_z + .035]
            detail_cam.lookat[:] = (1 - blend) * (booster.xpos + [0, 0, .09]) + blend * close_target
            detail_cam.distance = (1 - blend) * 3.45 + blend * .92
            detail_cam.azimuth = 113 + blend * 59
            detail_cam.elevation = -36 + blend * 29
            label(1188, 131, "飞行器跟拍" if blend < .5 else "捕获脚与承载轨", 29, MUTE)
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
            if blend > .70:
                for world in foot_world:
                    u, v = project(world, renderer.scene, model.vis.global_.fovy, WIDTH, HEIGHT)
                    ring = (u - 29, v - 29, u + 29, v + 29)
                    marker = ImageDraw.Draw(view)
                    marker.ellipse(ring, outline="#20313E", width=12)
                    marker.ellipse(ring, outline="#FCE396", width=8)
            canvas.paste(ImageOps.fit(view, (687, 384), method=Image.Resampling.LANCZOS), (1188, 180))
            label(1188, 585, PHASES[row.phase], 38, TEAL)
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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trajectory", type=Path, default=ROOT / "outputs/drone_demo/trajectory.csv")
    parser.add_argument("--glb", type=Path, default=ROOT / "cad/exports/TowerCatch_parallel.glb")
    parser.add_argument("--output", type=Path, default=ROOT / "assets/demo/drone_catch.mp4")
    parser.add_argument("--font")
    args = parser.parse_args()
    rows = pd.read_csv(args.trajectory)
    scene = args.trajectory.with_name("catch.xml")
    meshes = export_demo_meshes(args.glb, args.trajectory.parent / "meshes")
    preview = args.trajectory.with_name("preview.png")
    record(rows, scene, meshes, args.output, preview, cjk_font(args.font))
    print(f"{args.output}\n{preview}")


if __name__ == "__main__":
    main()
