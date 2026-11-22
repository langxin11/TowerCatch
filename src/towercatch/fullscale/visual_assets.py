"""Procedural 3D Visual Asset & MJCF Scene Builder for SpaceX Mechazilla 6-DOF Simulation.

Generates:
  1. High-resolution procedural PBR-style textures under ``<output_dir>/textures/``:
     - ``booster_steel.png``   : 304L stainless steel weld rings, stringers, cryo frost & thermal soot
     - ``interstage_vent.png`` : Slotted hot-staging ring with dark exhaust vents & bolted flanges
     - ``starbase_pad.png``    : Weathered Starbase concrete apron, OLM blast scorch halo & Boca Chica sand
     - ``gulf_water.png``      : Deep teal Gulf of Mexico directional wave ripples & coastal gradient
     - ``steel_truss.png``     : Industrial dark gunmetal structural steel with splice details
     - ``rail_pad.png``        : Safety-orange cushioned landing rail elastomer tread with hazard markings
  2. Watertight binary STL 3D meshes under ``<output_dir>/meshes/``:
     - ``raptor_bell.stl``     : Parabolic de Laval Raptor 3 rocket nozzle bell with throat manifold
     - ``gridfin_waffle.stl``  : Open 3D titanium waffle-lattice Super Heavy grid fin with root boss
  3. ``<output_dir>/mechazilla_scene.xml`` preserving exact 6-DOF collision & contact geometry.
"""
# ruff: noqa: E501

from __future__ import annotations

import math
from pathlib import Path
import struct
from typing import Any, List, Tuple

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

Vec3 = Tuple[float, float, float]
Tri = Tuple[Vec3, Vec3, Vec3]


# ==============================================================================
# 1. Procedural Texture Generators
# ==============================================================================


def build_booster_steel_texture(path: Path, width: int = 1024, height: int = 2048) -> None:
    """Generate 304L stainless steel ring-stacked hull texture (row 0 = top +41.5m, row H-1 = aft -26.0m)."""
    rng = np.random.default_rng(202611)
    y_norm = np.linspace(0.0, 1.0, height, dtype=np.float32)[:, None]  # 0=top, 1=bottom
    x_norm = np.linspace(0.0, 1.0, width, dtype=np.float32)[None, :]   # 0..1 around 360 deg

    # Base bright silver-steel reflectance (~208..224)
    base = np.full((height, width), 214.0, dtype=np.float32)

    # 37 stacked 1.8m stainless steel rings with subtle per-ring mill sheen variation
    n_rings = 37
    ring_idx = np.minimum((y_norm[:, 0] * n_rings).astype(int), n_rings - 1)
    ring_delta = rng.uniform(-7.5, 7.5, size=n_rings).astype(np.float32)
    base += ring_delta[ring_idx][:, None]

    # Fine horizontal circumferential brushing + subtle vertical stringer micro-ribbing (180 stringers)
    brush = rng.normal(0.0, 2.2, size=(height, width // 8)).astype(np.float32)
    brush_hi = np.repeat(brush, 8, axis=1)[:, :width]
    stringers = 2.6 * np.sin(2.0 * np.pi * 180.0 * x_norm)
    panel_waves = 3.2 * np.sin(2.0 * np.pi * 12.0 * x_norm + 0.7)
    base += brush_hi + stringers + panel_waves

    # Circumferential TIG/laser weld seams between every 1.8m barrel ring
    ring_phase = (y_norm * n_rings) % 1.0
    weld_mask = np.exp(-((ring_phase - 0.0) / 0.014) ** 2) + np.exp(-((ring_phase - 1.0) / 0.014) ** 2)
    base -= 26.0 * weld_mask

    # Vertical barrel weld seams (4 staggered vertical seams per ring)
    for r in range(n_rings):
        y0 = int(r * height / n_rings)
        y1 = int((r + 1) * height / n_rings)
        offset = (r * 0.27) % 1.0
        for k in range(4):
            xc = int(((offset + 0.25 * k) % 1.0) * width)
            for dx in (-1, 0, 1):
                base[y0:y1, (xc + dx) % width] -= 14.0 if dx == 0 else 6.0

    # Cryogenic LOX / LCH4 frost bands on middle propellants section (subtle cool bright sheen)
    frost1 = np.exp(-((y_norm - 0.36) / 0.11) ** 2)
    frost2 = np.exp(-((y_norm - 0.68) / 0.12) ** 2)
    frost = 0.55 * frost1 + 0.65 * frost2

    # Realistic boostback/entry thermal soot & aft Raptor plume scorch near bottom & top interstage
    aft_soot = np.clip((y_norm - 0.78) / 0.22, 0.0, 1.0) ** 1.65
    top_soot = np.clip((0.09 - y_norm) / 0.09, 0.0, 1.0) ** 1.8
    streak_noise = 0.80 + 0.20 * np.sin(2.0 * np.pi * 19.0 * x_norm + 1.3) * np.cos(2.0 * np.pi * 7.0 * x_norm)
    soot = np.clip((0.52 * aft_soot + 0.28 * top_soot) * streak_noise, 0.0, 0.85)

    # Compose RGB channels (cool blue-silver frost, warm dark-brownish charcoal soot)
    r_ch = base * (1.0 - 0.52 * soot) + 14.0 * frost
    g_ch = base * (1.0 - 0.56 * soot) + 17.0 * frost + 1.5
    b_ch = (base + 5.0) * (1.0 - 0.60 * soot) + 22.0 * frost

    # Dark vertical raceway / instrumentation stripe at x_norm = 0.0 and 0.5 (corresponds to +/-X_B chines)
    for x_center in (0.0, 0.5):
        dist = np.minimum(np.abs(x_norm - x_center), 1.0 - np.abs(x_norm - x_center))
        stripe = (dist < 0.009).astype(np.float32)
        r_ch = r_ch * (1.0 - stripe) + 52.0 * stripe
        g_ch = g_ch * (1.0 - stripe) + 56.0 * stripe
        b_ch = b_ch * (1.0 - stripe) + 62.0 * stripe

    rgb = np.stack([r_ch, g_ch, b_ch], axis=-1)
    img = Image.fromarray(np.clip(rgb, 0, 255).astype(np.uint8), mode="RGB")
    img.save(path, optimize=True)


def build_interstage_vent_texture(path: Path, width: int = 1024, height: int = 256) -> None:
    """Generate hot-staging ring texture with repeating dark exhaust vent slots & heavy steel ribs."""
    y_norm = np.linspace(0.0, 1.0, height, dtype=np.float32)[:, None]
    x_norm = np.linspace(0.0, 1.0, width, dtype=np.float32)[None, :]

    # Gunmetal / heat-treated Inconel-steel base
    base_r = np.full((height, width), 76.0, dtype=np.float32)
    base_g = np.full((height, width), 80.0, dtype=np.float32)
    base_b = np.full((height, width), 88.0, dtype=np.float32)

    # Top and bottom structural bolted flange rings
    flange = (y_norm < 0.16) | (y_norm > 0.82)
    base_r = np.where(flange, 98.0, base_r)
    base_g = np.where(flange, 102.0, base_g)
    base_b = np.where(flange, 110.0, base_b)

    # 72 vertical hot-staging exhaust vent slots in 2 horizontal tiers
    slot_phase = (x_norm * 72.0) % 1.0
    in_slot_x = (slot_phase > 0.22) & (slot_phase < 0.78)
    in_slot_y1 = (y_norm > 0.22) & (y_norm < 0.47)
    in_slot_y2 = (y_norm > 0.54) & (y_norm < 0.77)
    vent = in_slot_x & (in_slot_y1 | in_slot_y2)

    base_r = np.where(vent, 18.0, base_r)
    base_g = np.where(vent, 20.0, base_g)
    base_b = np.where(vent, 24.0, base_b)

    # Warm bronze/soot heat tint along upper rim from hot staging
    scorch = np.exp(-((y_norm - 0.12) / 0.10) ** 2)
    base_r += 14.0 * scorch
    base_g += 6.0 * scorch

    rgb = np.stack([base_r, base_g, base_b], axis=-1)
    Image.fromarray(np.clip(rgb, 0, 255).astype(np.uint8), mode="RGB").save(path, optimize=True)


def build_starbase_pad_texture(path: Path, size: int = 1024) -> None:
    """Generate weathered Starbase concrete launch pad, blast scorch zone, road & coastal sand."""
    rng = np.random.default_rng(7712)
    yy, xx = np.mgrid[0:size, 0:size].astype(np.float32)
    u = xx / size  # maps across X
    v = yy / size  # maps across Y

    # Fine multi-scale concrete grain
    grain = rng.normal(0.0, 5.5, size=(size, size)).astype(np.float32)
    coarse = np.array(
        Image.fromarray(rng.uniform(118, 152, size=(64, 64)).astype(np.uint8)).resize(
            (size, size), Image.Resampling.BILINEAR
        ),
        dtype=np.float32,
    )
    conc = coarse + grain

    # Concrete expansion joint grid
    grid_x = ((xx % 32) < 1.3).astype(np.float32)
    grid_y = ((yy % 32) < 1.3).astype(np.float32)
    joints = np.maximum(grid_x, grid_y)
    conc -= 16.0 * joints

    r_ch = conc * 1.02
    g_ch = conc * 1.00
    b_ch = conc * 0.95

    # Coastal Boca Chica dune/sand margin on far +X (beach side) & outer +/-Y edges
    beach_blend = np.clip((u - 0.80) / 0.18, 0.0, 1.0)
    side_blend = np.clip((np.abs(v - 0.5) - 0.36) / 0.13, 0.0, 1.0)
    sand_w = np.maximum(beach_blend, side_blend)
    sand_r = 186.0 + 0.35 * grain
    sand_g = 171.0 + 0.32 * grain
    sand_b = 144.0 + 0.28 * grain

    r_ch = (1.0 - sand_w) * r_ch + sand_w * sand_r
    g_ch = (1.0 - sand_w) * g_ch + sand_w * sand_g
    b_ch = (1.0 - sand_w) * b_ch + sand_w * sand_b

    # OLM blast scorch & water deluge exhaust stain centered around (u=0.68, v=0.50) -> world x=0, y=0
    dx = (u - 0.68) * 1.0
    dy = (v - 0.50) * 3.2
    rad = np.sqrt(dx * dx + dy * dy)
    scorch = np.exp(-((rad / 0.16) ** 2))
    rust_ring = np.exp(-(((rad - 0.11) / 0.045) ** 2))

    r_ch = r_ch * (1.0 - 0.62 * scorch) + 26.0 * rust_ring
    g_ch = g_ch * (1.0 - 0.66 * scorch) + 14.0 * rust_ring
    b_ch = b_ch * (1.0 - 0.70 * scorch) + 6.0 * rust_ring

    img = Image.fromarray(np.clip(np.stack([r_ch, g_ch, b_ch], axis=-1), 0, 255).astype(np.uint8))
    draw = ImageDraw.Draw(img)

    # Dark asphalt crawlerway / Highway 4 service road & yellow pad safety perimeter markings
    road_x0, road_x1 = int(0.18 * size), int(0.28 * size)
    draw.rectangle([road_x0, 0, road_x1, size], fill=(64, 67, 72))
    for y_dash in range(0, size, 28):
        draw.line([(road_x0 + road_x1) // 2, y_dash, (road_x0 + road_x1) // 2, y_dash + 14], fill=(218, 182, 58), width=2)

    # Circular yellow hazard ring around OLM zone
    cx, cy = int(0.68 * size), int(0.50 * size)
    draw.ellipse([cx - 96, cy - 32, cx + 96, cy + 32], outline=(212, 168, 46), width=3)

    img = img.filter(ImageFilter.SMOOTH_MORE)
    img.save(path, optimize=True)


def build_gulf_water_texture(path: Path, size: int = 512) -> None:
    """Generate deep teal-blue Gulf of Mexico directional wave texture."""
    yy, xx = np.mgrid[0:size, 0:size].astype(np.float32)
    u = xx / size
    v = yy / size

    swell1 = np.sin(2.0 * np.pi * (14.0 * u + 3.0 * v))
    swell2 = np.sin(2.0 * np.pi * (29.0 * u - 6.0 * v) + 1.1)
    chop = np.cos(2.0 * np.pi * (53.0 * u + 19.0 * v) + 0.4)
    wave = 0.50 * swell1 + 0.32 * swell2 + 0.18 * chop

    r_ch = 18.0 + 9.0 * wave
    g_ch = 72.0 + 16.0 * wave
    b_ch = 112.0 + 20.0 * wave

    # Subtle foam crests
    crest = np.clip(wave - 0.62, 0.0, 0.4) * 95.0
    rgb = np.stack([r_ch + crest, g_ch + crest, b_ch + crest], axis=-1)
    Image.fromarray(np.clip(rgb, 0, 255).astype(np.uint8), mode="RGB").save(path, optimize=True)


def build_steel_truss_texture(path: Path, size: int = 512) -> None:
    """Generate weathered dark gunmetal structural steel texture."""
    rng = np.random.default_rng(901)
    noise = rng.normal(0.0, 3.8, size=(size, size)).astype(np.float32)
    yy, xx = np.mgrid[0:size, 0:size].astype(np.float32)
    ribs = 3.0 * np.sin(2.0 * np.pi * xx / 32.0)
    seams = (((yy % 64) < 2.0) | ((xx % 64) < 2.0)).astype(np.float32) * -10.0

    r_ch = 54.0 + noise + ribs + seams
    g_ch = 60.0 + noise + ribs + seams
    b_ch = 69.0 + noise + ribs + seams
    rgb = np.stack([r_ch, g_ch, b_ch], axis=-1)
    Image.fromarray(np.clip(rgb, 0, 255).astype(np.uint8), mode="RGB").save(path, optimize=True)


def build_rail_pad_texture(path: Path, width: int = 512, height: int = 128) -> None:
    """Generate safety-orange cushioned landing rail pad texture with end hazard chevrons."""
    yy, xx = np.mgrid[0:height, 0:width].astype(np.float32)
    r_ch = np.full((height, width), 228.0, dtype=np.float32)
    g_ch = np.full((height, width), 104.0, dtype=np.float32)
    b_ch = np.full((height, width), 14.0, dtype=np.float32)

    # Segmented elastomer absorber pads every 32 px
    pad_seam = ((xx % 32) < 2.0).astype(np.float32)
    r_ch -= 45.0 * pad_seam
    g_ch -= 30.0 * pad_seam

    # Diagonal black hazard stripes on outer 14% ends of rail
    end_zone = (xx < 0.14 * width) | (xx > 0.86 * width)
    chevron = (((xx + yy) // 12) % 2 == 0) & end_zone
    r_ch = np.where(chevron, 34.0, r_ch)
    g_ch = np.where(chevron, 36.0, g_ch)
    b_ch = np.where(chevron, 40.0, b_ch)

    rgb = np.stack([r_ch, g_ch, b_ch], axis=-1)
    Image.fromarray(np.clip(rgb, 0, 255).astype(np.uint8), mode="RGB").save(path, optimize=True)


# ==============================================================================
# 2. Procedural Watertight STL Mesh Generators (`raptor_bell.stl`, `gridfin_waffle.stl`)
# ==============================================================================


def _write_binary_stl(path: Path, triangles: List[Tri], header_text: str = "MuJoCo Procedural Mesh") -> None:
    """Write a list of 3D triangles to a standard binary STL file with outward face normals."""
    hdr = header_text.encode("ascii", errors="ignore")[:80].ljust(80, b"\x00")
    with path.open("wb") as f:
        f.write(hdr)
        f.write(struct.pack("<I", len(triangles)))
        for p0, p1, p2 in triangles:
            a = np.array(p0, dtype=np.float64)
            b = np.array(p1, dtype=np.float64)
            c = np.array(p2, dtype=np.float64)
            n = np.cross(b - a, c - a)
            norm = np.linalg.norm(n)
            if norm > 1e-12:
                n /= norm
            else:
                n = np.array([0.0, 0.0, 1.0])
            f.write(
                struct.pack(
                    "<12fH",
                    float(n[0]), float(n[1]), float(n[2]),
                    float(a[0]), float(a[1]), float(a[2]),
                    float(b[0]), float(b[1]), float(b[2]),
                    float(c[0]), float(c[1]), float(c[2]),
                    0,
                )
            )


def _add_box_tris(tris: List[Tri], x0: float, x1: float, y0: float, y1: float, z0: float, z1: float) -> None:
    """Append 12 outward-oriented triangles for an axis-aligned box `[x0,x1]x[y0,y1]x[z0,z1]`."""
    v000, v100, v110, v010 = (x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0)
    v001, v101, v111, v011 = (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)
    quads = [
        (v000, v010, v110, v100),  # -Z
        (v001, v101, v111, v011),  # +Z
        (v000, v100, v101, v001),  # -Y
        (v110, v010, v011, v111),  # +Y
        (v010, v000, v001, v011),  # -X
        (v100, v110, v111, v101),  # +X
    ]
    for a, b, c, d in quads:
        tris.append((a, b, c))
        tris.append((a, c, d))


def _add_strut_tris(
    tris: List[Tri], p_start: Tuple[float, float], p_end: Tuple[float, float], half_t: float, z0: float, z1: float
) -> None:
    """Append 12 triangles for a thin vertical blade from 2D `(x,y)` `p_start` to `p_end` spanning `[z0,z1]`."""
    dx = p_end[0] - p_start[0]
    dy = p_end[1] - p_start[1]
    L = math.hypot(dx, dy)
    if L < 1e-9:
        return
    nx, ny = -dy / L * half_t, dx / L * half_t
    b0 = (p_start[0] - nx, p_start[1] - ny, z0)
    b1 = (p_end[0] - nx, p_end[1] - ny, z0)
    b2 = (p_end[0] + nx, p_end[1] + ny, z0)
    b3 = (p_start[0] + nx, p_start[1] + ny, z0)
    t0 = (b0[0], b0[1], z1)
    t1 = (b1[0], b1[1], z1)
    t2 = (b2[0], b2[1], z1)
    t3 = (b3[0], b3[1], z1)
    quads = [
        (b0, b3, b2, b1),
        (t0, t1, t2, t3),
        (b0, b1, t1, t0),
        (b2, b3, t3, t2),
        (b3, b0, t0, t3),
        (b1, b2, t2, t1),
    ]
    for a, b, c, d in quads:
        tris.append((a, b, c))
        tris.append((a, c, d))


def build_raptor_bell_stl(path: Path) -> None:
    """Generate a watertight parabolic de Laval Raptor 3 bell nozzle (`z = 0` gimbal top -> `z = -2.25 m` exit)."""
    n_seg = 24
    # Profile `(z, r_outer, r_inner)` from powerhead throat (`z=0`) to bell exit (`z=-2.25`)
    profile = [
        (0.00, 0.42, 0.00),
        (-0.22, 0.34, 0.24),  # Throat + regenerative cooling manifold collar
        (-0.55, 0.56, 0.49),
        (-1.05, 0.80, 0.74),
        (-1.62, 0.96, 0.91),
        (-2.25, 1.05, 1.00),  # Parabolic nozzle exit lip (D_exit ~ 1.3..1.4m after 0.65 scale)
    ]
    angles = [2.0 * math.pi * i / n_seg for i in range(n_seg)]
    tris: List[Tri] = []

    # Outer parabolic bell wall + top cap
    for k in range(len(profile) - 1):
        z0, ro0, _ = profile[k]
        z1, ro1, _ = profile[k + 1]
        for i in range(n_seg):
            a0, a1 = angles[i], angles[(i + 1) % n_seg]
            p00 = (ro0 * math.cos(a0), ro0 * math.sin(a0), z0)
            p10 = (ro0 * math.cos(a1), ro0 * math.sin(a1), z0)
            p11 = (ro1 * math.cos(a1), ro1 * math.sin(a1), z1)
            p01 = (ro1 * math.cos(a0), ro1 * math.sin(a0), z1)
            tris.append((p00, p01, p11))
            tris.append((p00, p11, p10))

    # Top solid cap at z=0
    top_c = (0.0, 0.0, 0.0)
    ro_top = profile[0][1]
    for i in range(n_seg):
        a0, a1 = angles[i], angles[(i + 1) % n_seg]
        tris.append((top_c, (ro_top * math.cos(a0), ro_top * math.sin(a0), 0.0), (ro_top * math.cos(a1), ro_top * math.sin(a1), 0.0)))

    # Inner bell wall (from exit lip up to throat recessed cap at z=-0.22)
    for k in range(1, len(profile) - 1):
        z0, _, ri0 = profile[k]
        z1, _, ri1 = profile[k + 1]
        for i in range(n_seg):
            a0, a1 = angles[i], angles[(i + 1) % n_seg]
            p00 = (ri0 * math.cos(a0), ri0 * math.sin(a0), z0)
            p10 = (ri0 * math.cos(a1), ri0 * math.sin(a1), z0)
            p11 = (ri1 * math.cos(a1), ri1 * math.sin(a1), z1)
            p01 = (ri1 * math.cos(a0), ri1 * math.sin(a0), z1)
            tris.append((p00, p10, p11))
            tris.append((p00, p11, p01))

    # Inner throat cap at z=-0.22 (facing -Z)
    th_z, _, ri_th = profile[1]
    th_c = (0.0, 0.0, th_z)
    for i in range(n_seg):
        a0, a1 = angles[i], angles[(i + 1) % n_seg]
        tris.append((th_c, (ri_th * math.cos(a1), ri_th * math.sin(a1), th_z), (ri_th * math.cos(a0), ri_th * math.sin(a0), th_z)))

    # Bottom annular nozzle lip ring at z=-2.25
    z_lip, ro_lip, ri_lip = profile[-1]
    for i in range(n_seg):
        a0, a1 = angles[i], angles[(i + 1) % n_seg]
        po0 = (ro_lip * math.cos(a0), ro_lip * math.sin(a0), z_lip)
        po1 = (ro_lip * math.cos(a1), ro_lip * math.sin(a1), z_lip)
        pi1 = (ri_lip * math.cos(a1), ri_lip * math.sin(a1), z_lip)
        pi0 = (ri_lip * math.cos(a0), ri_lip * math.sin(a0), z_lip)
        tris.append((po0, pi0, pi1))
        tris.append((po0, pi1, po1))

    _write_binary_stl(path, tris, "SpaceX Raptor 3 Parabolic Bell Nozzle")


def build_gridfin_waffle_stl(path: Path) -> None:
    """Generate an open 3D titanium waffle-lattice Super Heavy Grid Fin extending along `+X` (`0..3.65 m`).

    Fin lies horizontally (`X`: span `0..3.65 m`, `Y`: chord `-1.45..+1.45 m`, `Z`: waffle depth `-0.24..+0.24 m`)
    so air flows freely vertically through the open 3D diagonal diamond cells during descent!
    """
    tris: List[Tri] = []
    span = 3.65
    half_c = 1.45
    z0, z1 = -0.24, 0.24
    frame_t = 0.085

    # Heavy root mounting boss & actuator shaft collar at x = -0.25 .. 0.22
    _add_box_tris(tris, -0.28, 0.22, -0.52, 0.52, -0.34, 0.34)

    # Outer titanium frame perimeter with scalloped leading/trailing border
    _add_box_tris(tris, 0.0, span, -half_c, -half_c + frame_t, z0, z1)
    _add_box_tris(tris, 0.0, span, half_c - frame_t, half_c, z0, z1)
    _add_box_tris(tris, 0.0, frame_t * 1.4, -half_c, half_c, z0, z1)
    _add_box_tris(tris, span - frame_t, span, -half_c, half_c, z0 * 0.82, z1 * 0.82)

    # Longitudinal center spine rib
    _add_box_tris(tris, 0.0, span, -0.04, 0.04, z0, z1)

    # Diagonal +/-45 deg open waffle lattice blades clipped to `[0.08, span-0.06] x [-half_c+0.06, half_c-0.06]`
    x_min, x_max = 0.06, span - 0.06
    y_min, y_max = -half_c + 0.06, half_c - 0.06

    def clip_line_to_rect(c_val: float, slope: float) -> Tuple[Tuple[float, float], Tuple[float, float]] | None:
        pts: List[Tuple[float, float]] = []
        for xv in (x_min, x_max):
            yv = slope * xv + c_val
            if y_min - 1e-6 <= yv <= y_max + 1e-6:
                pts.append((xv, float(np.clip(yv, y_min, y_max))))
        for yv in (y_min, y_max):
            xv = (yv - c_val) / slope
            if x_min - 1e-6 <= xv <= x_max + 1e-6:
                pts.append((float(np.clip(xv, x_min, x_max)), yv))
        # Deduplicate endpoints
        uniq: List[Tuple[float, float]] = []
        for p in pts:
            if all(math.hypot(p[0] - q[0], p[1] - q[1]) > 1e-3 for q in uniq):
                uniq.append(p)
        if len(uniq) >= 2:
            return uniq[0], uniq[1]
        return None

    pitch = 0.56
    for c_val in np.arange(-4.8, 4.81, pitch):
        for slope in (1.0, -1.0):
            seg = clip_line_to_rect(float(c_val), slope)
            if seg is not None:
                _add_strut_tris(tris, seg[0], seg[1], half_t=0.024, z0=z0 * 0.90, z1=z1 * 0.90)

    _write_binary_stl(path, tris, "SpaceX Super Heavy Open Waffle Grid Fin")


# ==============================================================================
# 3. High-Detail MuJoCo 4.0 MJCF Scene Generator (`mechazilla_scene.xml`)
# ==============================================================================


def build_mechazilla_scene_xml(path: Path) -> None:
    """Generate `sim_6dof/mechazilla_scene.xml` with open-truss OLIT, Chopsticks & 33 Raptor 3 nozzles."""
    lines: List[str] = []
    add = lines.append

    add('<mujoco model="spacex_mechazilla_6dof_catch">')
    add('  <compiler angle="radian" autolimits="true" inertiafromgeom="false" meshdir="meshes" texturedir="textures"/>')
    add('  <option timestep="0.005" gravity="0 0 -9.80665" integrator="RK4" iterations="80" tolerance="1e-10"/>')
    add('  <statistic center="0 0 95" extent="220"/>')
    add("")
    add("  <visual>")
    add('    <global offwidth="1280" offheight="720"/>')
    add('    <headlight ambient="0.26 0.28 0.33" diffuse="0.32 0.32 0.30" specular="0.18 0.18 0.18"/>')
    add('    <rgba haze="0.86 0.81 0.76 1"/>')
    add('    <quality shadowsize="1024" offsamples="2"/>')
    add('    <map znear="0.008" zfar="25.0" fogstart="4.8" fogend="18.5" shadowclip="0.48"/>')
    add("  </visual>")
    add("")
    add("  <asset>")
    add('    <!-- Golden-hour Texas coastal skybox -->')
    add('    <texture name="skybox" type="skybox" builtin="gradient" rgb1="0.17 0.37 0.65" rgb2="0.88 0.80 0.72" width="512" height="512"/>')
    add('    <!-- Procedural PBR-style 2D textures -->')
    add('    <texture name="tex_booster_steel" type="2d" file="booster_steel.png"/>')
    add('    <texture name="tex_interstage" type="2d" file="interstage_vent.png"/>')
    add('    <texture name="tex_pad" type="2d" file="starbase_pad.png"/>')
    add('    <texture name="tex_ocean" type="2d" file="gulf_water.png"/>')
    add('    <texture name="tex_truss" type="2d" file="steel_truss.png"/>')
    add('    <texture name="tex_rail" type="2d" file="rail_pad.png"/>')
    add("")
    add('    <!-- Procedural 3D STL aerospace meshes -->')
    add('    <mesh name="mesh_raptor_bell" file="raptor_bell.stl" scale="0.62 0.62 0.82"/>')
    add('    <mesh name="mesh_raptor_center" file="raptor_bell.stl" scale="0.68 0.68 0.92"/>')
    add('    <mesh name="mesh_gridfin" file="gridfin_waffle.stl" scale="1.0 1.0 1.0"/>')
    add("")
    add('    <!-- Surface materials -->')
    add('    <material name="mat_pad" texture="tex_pad" texrepeat="1 1" specular="0.12" shininess="0.2" reflectance="0.02"/>')
    add('    <material name="mat_ocean" texture="tex_ocean" texrepeat="10 14" specular="0.68" shininess="0.78" reflectance="0.16"/>')
    add('    <material name="mat_steel" texture="tex_booster_steel" specular="0.82" shininess="0.88" reflectance="0.20"/>')
    add('    <material name="mat_chrome" rgba="0.84 0.86 0.90 1" specular="0.90" shininess="0.92" reflectance="0.24"/>')
    add('    <material name="mat_cryotank" rgba="0.91 0.92 0.94 1" specular="0.55" shininess="0.65" reflectance="0.08"/>')
    add('    <material name="mat_interstage" texture="tex_interstage" specular="0.48" shininess="0.55"/>')
    add('    <material name="mat_gridfin" rgba="0.23 0.25 0.28 1" specular="0.58" shininess="0.65"/>')
    add('    <material name="mat_nozzle" rgba="0.20 0.21 0.24 1" specular="0.65" shininess="0.72"/>')
    add('    <material name="mat_nozzle_hot" rgba="1.00 0.72 0.34 1" emission="0.92" specular="0.2"/>')
    add('    <material name="mat_tower" texture="tex_truss" texrepeat="2 12" specular="0.35" shininess="0.42"/>')
    add('    <material name="mat_arm" rgba="0.17 0.20 0.24 1" specular="0.42" shininess="0.50"/>')
    add('    <material name="mat_dark_metal" rgba="0.11 0.13 0.16 1" specular="0.35" shininess="0.40"/>')
    add('    <material name="mat_rail" texture="tex_rail" specular="0.45" shininess="0.50"/>')
    add('    <material name="mat_pin" rgba="0.06 0.76 0.56 1" specular="0.75" shininess="0.80"/>')
    add('    <material name="mat_beacon" rgba="1.00 0.16 0.10 1" emission="0.95"/>')
    add('    <!-- Multi-layer methalox CH4/LOX supersonic plume materials -->')
    add('    <material name="mat_plume_core" rgba="0.74 0.89 1.00 0.94" emission="1.00" specular="0.0"/>')
    add('    <material name="mat_plume_mach" rgba="1.00 0.96 0.82 0.92" emission="1.00" specular="0.0"/>')
    add('    <material name="mat_plume_mid" rgba="1.00 0.56 0.12 0.62" emission="0.96" specular="0.0"/>')
    add('    <material name="mat_plume_outer" rgba="0.98 0.34 0.06 0.30" emission="0.88" specular="0.0"/>')
    add("  </asset>")
    add("")
    add("  <default>")
    add('    <geom condim="3" friction="0.75 0.02 0.002" solref="0.015 1.0" solimp="0.95 0.99 0.002"/>')
    add("  </default>")
    add("")
    add("  <worldbody>")
    add("    <!-- Golden-hour Texas coastal sun + sky fill + warm concrete pad bounce -->")
    add('    <light name="sun" pos="185 -115 225" dir="-0.72 0.28 -0.63" diffuse="0.98 0.90 0.80" specular="0.62 0.58 0.52" directional="true" castshadow="true"/>')
    add('    <light name="fill" pos="-90 130 190" dir="0.48 -0.45 -0.75" diffuse="0.38 0.44 0.54" directional="true" castshadow="false"/>')
    add('    <light name="pad_bounce" pos="20 0 2" dir="-0.15 0.0 0.99" diffuse="0.16 0.15 0.14" directional="true" castshadow="false"/>')
    add("")
    add("    <!-- Broadcast & Engineering Cameras -->")
    add('    <camera name="cam_overview" pos="150 -190 215" xyaxes="0.78 0.62 0.0 -0.15 0.19 0.97" fovy="55"/>')
    add('    <camera name="cam_catch_closeup" pos="50 -60 129" mode="targetbody" target="carriage" fovy="44"/>')
    add('    <camera name="cam_hero_low" pos="72 -78 52" mode="targetbody" target="booster" fovy="56"/>')
    add('    <camera name="cam_front_slot" pos="36 -18 113" mode="targetbody" target="carriage" fovy="36"/>')
    add("")
    add("    <!-- Ground Pad & Offshore Gulf Water (exact collision boxes preserved) -->")
    add('    <geom name="ground_pad" type="box" pos="-20 0 -1.0" size="55 180 1.0" material="mat_pad" contype="1" conaffinity="1"/>')
    add('    <geom name="gulf_water" type="box" pos="215 0 -1.2" size="180 280 1.0" material="mat_ocean" contype="1" conaffinity="1"/>')
    add("")
    add("    <!-- Starbase Propellant GSE Tank Farm Backdrop (visual-only scale reference) -->")
    add('    <geom name="tank_berm" type="box" pos="-50 -58 2.2" size="11.5 28.0 2.2" material="mat_tower" contype="0" conaffinity="0"/>')
    for idx, ty in enumerate([-78.0, -68.0, -58.0, -48.0, -38.0]):
        mat = "mat_cryotank" if idx % 2 == 0 else "mat_steel"
        add(f'    <geom name="gse_tank_{idx}" type="cylinder" fromto="-50 {ty:.1f} 0.0 -50 {ty:.1f} 31.0" size="4.3" material="{mat}" contype="0" conaffinity="0"/>')
        add(f'    <geom name="gse_dome_{idx}" type="ellipsoid" pos="-50 {ty:.1f} 31.0" size="4.3 4.3 2.4" material="{mat}" contype="0" conaffinity="0"/>')
    add("")
    add("    <!-- ================================================================== -->")
    add("    <!-- 9-Segment Open Steel Lattice OLIT Tower (Mechazilla, 146 m + mast) -->")
    add("    <!-- ================================================================== -->")
    add('    <body name="olit_tower" pos="-16.0 0.0 0.0">')
    add('      <!-- Invisible group-3 physics core preserves 100% identical collision model -->')
    add('      <geom name="tower_core" type="box" pos="0 0 73.0" size="5.0 5.0 73.0" group="3" contype="1" conaffinity="1"/>')
    add('      <!-- Concrete tower foundation pedestal -->')
    add('      <geom name="tower_plinth" type="box" pos="0 0 1.2" size="6.4 6.4 1.2" material="mat_dark_metal" contype="0" conaffinity="0"/>')
    add('      <!-- 4 Main Corner Steel Columns -->')
    add('      <geom name="col_fl" type="cylinder" fromto="4.9 4.9 0 4.9 4.9 146" size="0.64" material="mat_tower" contype="0" conaffinity="0"/>')
    add('      <geom name="col_fr" type="cylinder" fromto="4.9 -4.9 0 4.9 -4.9 146" size="0.64" material="mat_tower" contype="0" conaffinity="0"/>')
    add('      <geom name="col_bl" type="cylinder" fromto="-4.9 4.9 0 -4.9 4.9 146" size="0.64" material="mat_tower" contype="0" conaffinity="0"/>')
    add('      <geom name="col_br" type="cylinder" fromto="-4.9 -4.9 0 -4.9 -4.9 146" size="0.64" material="mat_tower" contype="0" conaffinity="0"/>')
    add('      <!-- Front Chopsticks Carriage Guide Tracks + Cryogenic Riser Pipes -->')
    add('      <geom name="track_l" type="cylinder" fromto="5.42 4.9 4 5.42 4.9 144" size="0.20" material="mat_chrome" contype="0" conaffinity="0"/>')
    add('      <geom name="track_r" type="cylinder" fromto="5.42 -4.9 4 5.42 -4.9 144" size="0.20" material="mat_chrome" contype="0" conaffinity="0"/>')
    add('      <geom name="riser_lox" type="cylinder" fromto="-4.6 1.6 0 -4.6 1.6 118" size="0.36" material="mat_cryotank" contype="0" conaffinity="0"/>')
    add('      <geom name="riser_ch4" type="cylinder" fromto="-4.6 -1.6 0 -4.6 -1.6 118" size="0.36" material="mat_cryotank" contype="0" conaffinity="0"/>')
    add('      <geom name="elev_core" type="box" pos="-2.9 0 72" size="1.1 1.4 72" material="mat_dark_metal" contype="0" conaffinity="0"/>')

    # 9 modular 16m open steel lattice bays (z = 0 .. 144 m)
    for bay in range(9):
        z0 = bay * 16.0
        z1 = (bay + 1) * 16.0
        zm = 0.5 * (z0 + z1)
        # Horizontal perimeter box ring girders at z1
        add(f'      <geom name="girder_f_{bay}" type="capsule" fromto="4.9 -4.9 {z1:.1f} 4.9 4.9 {z1:.1f}" size="0.28" material="mat_arm" contype="0" conaffinity="0"/>')
        add(f'      <geom name="girder_b_{bay}" type="capsule" fromto="-4.9 -4.9 {z1:.1f} -4.9 4.9 {z1:.1f}" size="0.28" material="mat_arm" contype="0" conaffinity="0"/>')
        add(f'      <geom name="girder_l_{bay}" type="capsule" fromto="-4.9 4.9 {z1:.1f} 4.9 4.9 {z1:.1f}" size="0.28" material="mat_arm" contype="0" conaffinity="0"/>')
        add(f'      <geom name="girder_r_{bay}" type="capsule" fromto="-4.9 -4.9 {z1:.1f} 4.9 -4.9 {z1:.1f}" size="0.28" material="mat_arm" contype="0" conaffinity="0"/>')
        # X-bracing diagonals on Left (+Y), Right (-Y), and Back (-X) faces
        add(f'      <geom name="xbl1_{bay}" type="capsule" fromto="-4.9 4.9 {z0:.1f} 4.9 4.9 {z1:.1f}" size="0.19" material="mat_tower" contype="0" conaffinity="0"/>')
        add(f'      <geom name="xbl2_{bay}" type="capsule" fromto="4.9 4.9 {z0:.1f} -4.9 4.9 {z1:.1f}" size="0.19" material="mat_tower" contype="0" conaffinity="0"/>')
        add(f'      <geom name="xbr1_{bay}" type="capsule" fromto="-4.9 -4.9 {z0:.1f} 4.9 -4.9 {z1:.1f}" size="0.19" material="mat_tower" contype="0" conaffinity="0"/>')
        add(f'      <geom name="xbr2_{bay}" type="capsule" fromto="4.9 -4.9 {z0:.1f} -4.9 -4.9 {z1:.1f}" size="0.19" material="mat_tower" contype="0" conaffinity="0"/>')
        add(f'      <geom name="xbb1_{bay}" type="capsule" fromto="-4.9 -4.9 {z0:.1f} -4.9 4.9 {z1:.1f}" size="0.19" material="mat_tower" contype="0" conaffinity="0"/>')
        add(f'      <geom name="xbb2_{bay}" type="capsule" fromto="-4.9 4.9 {z0:.1f} -4.9 -4.9 {z1:.1f}" size="0.19" material="mat_tower" contype="0" conaffinity="0"/>')
        # Front face K-brace for rigidity without obstructing carriage
        add(f'      <geom name="kbf1_{bay}" type="capsule" fromto="4.9 -4.9 {z0:.1f} 4.9 0.0 {zm:.1f}" size="0.16" material="mat_tower" contype="0" conaffinity="0"/>')
        add(f'      <geom name="kbf2_{bay}" type="capsule" fromto="4.9 4.9 {z0:.1f} 4.9 0.0 {zm:.1f}" size="0.16" material="mat_tower" contype="0" conaffinity="0"/>')

    add("      <!-- Tower Top Pulley Crown, Hoist Cables & Aviation Beacon Mast -->")
    add('      <geom name="crown_deck" type="box" pos="0.6 0 146.8" size="6.4 6.0 1.4" material="mat_arm" contype="0" conaffinity="0"/>')
    add('      <geom name="sheave_l" type="cylinder" fromto="5.6 4.4 146.5 5.6 5.4 146.5" size="1.1" material="mat_rail" contype="0" conaffinity="0"/>')
    add('      <geom name="sheave_r" type="cylinder" fromto="5.6 -5.4 146.5 5.6 -4.4 146.5" size="1.1" material="mat_rail" contype="0" conaffinity="0"/>')
    add('      <geom name="hoist_cable_l1" type="cylinder" fromto="5.8 4.9 111.0 5.8 4.9 146.5" size="0.07" material="mat_chrome" contype="0" conaffinity="0"/>')
    add('      <geom name="hoist_cable_r1" type="cylinder" fromto="5.8 -4.9 111.0 5.8 -4.9 146.5" size="0.07" material="mat_chrome" contype="0" conaffinity="0"/>')
    add('      <geom name="tower_mast" type="cylinder" fromto="0 0 148.2 0 0 160.5" size="0.32" material="mat_chrome" contype="0" conaffinity="0"/>')
    add('      <geom name="mast_beacon" type="sphere" pos="0 0 160.9" size="0.55" material="mat_beacon" contype="0" conaffinity="0"/>')
    add('      <!-- Parked Ship Quick-Disconnect (SQD) Swing Arm at z=66m -->')
    add('      <geom name="sqd_arm" type="capsule" fromto="4.8 5.2 66.0 11.5 9.8 66.0" size="0.52" material="mat_arm" contype="0" conaffinity="0"/>')
    add("")
    add("      <!-- Detailed 6-Leg Orbital Launch Mount (OLM) centered at world (0, 0) -> local (16, 0) -->")
    add('      <geom name="olm_deluge_pad" type="cylinder" pos="16.0 0 0.25" size="9.5 0.25" material="mat_dark_metal" contype="0" conaffinity="0"/>')
    add('      <geom name="olm_ring_outer" type="cylinder" pos="16.0 0 18.0" size="6.8 2.1" material="mat_arm" contype="0" conaffinity="0"/>')
    add('      <geom name="olm_ring_bore" type="cylinder" pos="16.0 0 18.0" size="4.6 2.14" material="mat_dark_metal" contype="0" conaffinity="0"/>')
    add('      <geom name="olm_bqd_hood" type="box" pos="9.6 1.8 21.8" size="1.2 1.1 2.2" material="mat_arm" contype="0" conaffinity="0"/>')
    for li in range(6):
        ang = math.radians(30.0 + 60.0 * li)
        lx_top = 16.0 + 5.6 * math.cos(ang)
        ly_top = 5.6 * math.sin(ang)
        lx_bot = 16.0 + 6.9 * math.cos(ang)
        ly_bot = 6.9 * math.sin(ang)
        add(f'      <geom name="olm_leg_{li}" type="capsule" fromto="{lx_bot:.2f} {ly_bot:.2f} 0.2 {lx_top:.2f} {ly_top:.2f} 17.2" size="0.95" material="mat_tower" contype="0" conaffinity="0"/>')
    add("")
    add("      <!-- ================================================================ -->")
    add("      <!-- Pad B V2 Carriage & Open-Truss Articulated Chopsticks (z = 108m) -->")
    add("      <!-- ================================================================ -->")
    add('      <body name="carriage" pos="5.0 0.0 108.0">')
    add('        <geom name="carriage_frame" type="box" pos="-0.6 0 0" size="1.3 6.8 3.4" material="mat_arm" contype="0" conaffinity="0"/>')
    add('        <geom name="carriage_collar_l" type="box" pos="-0.4 5.2 0" size="1.8 1.2 4.2" material="mat_dark_metal" contype="0" conaffinity="0"/>')
    add('        <geom name="carriage_collar_r" type="box" pos="-0.4 -5.2 0" size="1.8 1.2 4.2" material="mat_dark_metal" contype="0" conaffinity="0"/>')

    # Helper to emit Left (+1) and Right (-1) symmetric Chopsticks arms with open truss & hydraulic dampers
    for side_name, sgn in (("left", 1.0), ("right", -1.0)):
        rng_str = "0.0 0.72" if sgn > 0 else "-0.72 0.0"
        add("")
        add(f"        <!-- {side_name.upper()} CHOPSTICK OPEN-TRUSS ARM -->")
        add(f'        <body name="arm_{side_name}" pos="0.0 {6.2 * sgn:.2f} 0.0">')
        add(f'          <inertial pos="10.0 {0.6 * sgn:.2f} 0.0" mass="75000" diaginertia="2.5e5 3.5e6 3.6e6"/>')
        add(f'          <joint name="arm_{side_name}_hinge" type="hinge" axis="0 0 1" pos="0 0 0" range="{rng_str}" damping="4.0e7"/>')
        # Hinge barrel + actuator cylinder
        add(f'          <geom name="arm_{side_name}_pivot" type="cylinder" fromto="0 0 -3.2 0 0 2.8" size="0.82" material="mat_dark_metal" contype="0" conaffinity="0"/>')
        add(f'          <geom name="arm_{side_name}_act" type="capsule" fromto="-0.8 {1.5 * sgn:.2f} 0.6 5.6 {1.4 * sgn:.2f} 0.6" size="0.32" material="mat_chrome" contype="0" conaffinity="0"/>')
        # Open space-frame main steel chords (inner & outer, top & bottom, tapering toward tip x=22.2m)
        y_in = 0.15 * sgn
        y_out = 1.45 * sgn
        y_tip = 0.65 * sgn
        add(f'          <geom name="arm_{side_name}_top_in" type="capsule" fromto="0.0 {y_in:.2f} 1.45 22.0 {y_in:.2f} 1.25" size="0.24" material="mat_arm" contype="0" conaffinity="0"/>')
        add(f'          <geom name="arm_{side_name}_bot_in" type="capsule" fromto="0.0 {y_in:.2f} -2.35 22.0 {y_in:.2f} -1.65" size="0.24" material="mat_arm" contype="0" conaffinity="0"/>')
        add(f'          <geom name="arm_{side_name}_top_out" type="capsule" fromto="0.0 {y_out:.2f} 1.45 22.0 {y_tip:.2f} 1.25" size="0.26" material="mat_arm" contype="0" conaffinity="0"/>')
        add(f'          <geom name="arm_{side_name}_bot_out" type="capsule" fromto="0.0 {y_out:.2f} -2.35 22.0 {y_tip:.2f} -1.65" size="0.26" material="mat_arm" contype="0" conaffinity="0"/>')
        # 6 bays of diagonal Warren truss web struts
        xs = [0.4, 4.0, 7.6, 11.2, 14.8, 18.4, 21.8]
        for bi in range(len(xs) - 1):
            xa, xb = xs[bi], xs[bi + 1]
            ya_o = y_out + (y_tip - y_out) * (xa / 22.0)
            yb_o = y_out + (y_tip - y_out) * (xb / 22.0)
            za_b = -2.35 + 0.70 * (xa / 22.0)
            zb_b = -2.35 + 0.70 * (xb / 22.0)
            # Vertical post + diagonal web + horizontal cross-tie
            add(f'          <geom name="arm_{side_name}_vp_{bi}" type="capsule" fromto="{xb:.1f} {yb_o:.2f} {zb_b:.2f} {xb:.1f} {yb_o:.2f} 1.32" size="0.16" material="mat_tower" contype="0" conaffinity="0"/>')
            add(f'          <geom name="arm_{side_name}_dg_{bi}" type="capsule" fromto="{xa:.1f} {ya_o:.2f} {za_b:.2f} {xb:.1f} {yb_o:.2f} 1.32" size="0.15" material="mat_tower" contype="0" conaffinity="0"/>')
            add(f'          <geom name="arm_{side_name}_xt_{bi}" type="capsule" fromto="{xb:.1f} {y_in:.2f} 1.32 {xb:.1f} {yb_o:.2f} 1.32" size="0.15" material="mat_dark_metal" contype="0" conaffinity="0"/>')
            add(f'          <geom name="arm_{side_name}_xb_{bi}" type="capsule" fromto="{xb:.1f} {y_in:.2f} {zb_b:.2f} {xb:.1f} {yb_o:.2f} {zb_b:.2f}" size="0.15" material="mat_dark_metal" contype="0" conaffinity="0"/>')

        # Lower stabilizer pad + fixed hydraulic damper cylinder barrels under the landing rail
        add(f'          <geom name="arm_{side_name}_stab" type="box" pos="11.5 {-0.20 * sgn:.2f} -3.1" size="3.8 0.45 0.65" material="mat_dark_metal" contype="0" conaffinity="0"/>')
        for di, dx_cyl in enumerate([5.0, 11.5, 18.0]):
            add(f'          <geom name="arm_{side_name}_hyd_barrel_{di}" type="cylinder" fromto="{dx_cyl:.1f} {-0.45 * sgn:.2f} -0.5 {dx_cyl:.1f} {-0.45 * sgn:.2f} 1.15" size="0.24" material="mat_dark_metal" contype="0" conaffinity="0"/>')

        # Shock-absorbing landing rail (100% identical collision boxes, joint & spring-damper parameters!)
        add(f'          <body name="rail_{side_name}" pos="11.5 {-0.75 * sgn:.2f} 1.6">')
        add('            <inertial pos="0 0 0" mass="12000" diaginertia="2.0e4 3.2e5 3.2e5"/>')
        add(f'            <joint name="rail_{side_name}_slide" type="slide" axis="0 0 1" range="-0.95 0.0" stiffness="1.65e6" damping="8.25e5" springref="0.273"/>')
        add(f'            <geom name="rail_{side_name}_geom" type="box" pos="0 0 0" size="9.5 0.65 0.40" material="mat_rail" contype="1" conaffinity="1"/>')
        add(f'            <geom name="rail_{side_name}_lip" type="box" pos="0 {0.72 * sgn:.2f} 0.55" size="9.5 0.12 0.45" material="mat_arm" contype="1" conaffinity="1"/>')
        for di, dx_rod in enumerate([-6.5, 0.0, 6.5]):
            add(f'            <geom name="rail_{side_name}_piston_{di}" type="cylinder" fromto="{dx_rod:.1f} {0.30 * sgn:.2f} -1.45 {dx_rod:.1f} {0.30 * sgn:.2f} -0.25" size="0.14" material="mat_chrome" contype="0" conaffinity="0"/>')
        add("          </body>")
        add("        </body>")

    add("      </body>")
    add("    </body>")
    add("")
    add("    <!-- ======================================================================= -->")
    add("    <!-- 6-DOF Free-Body Super Heavy Block 3 Booster (H=72.3 m, D=9.0 m, 33 Eng) -->")
    add("    <!-- ======================================================================= -->")
    add('    <body name="booster" pos="65.0 22.0 410.0">')
    add('      <freejoint name="booster_free"/>')
    add('      <inertial pos="0 0 0" mass="315000" diaginertia="1.12e8 1.12e8 5.60e6"/>')
    add("")
    add("      <!-- Main 304L stainless steel ring-welded tank hull (exact collision cylinder preserved) -->")
    add('      <geom name="booster_hull" type="cylinder" fromto="0 0 -26.0 0 0 41.5" size="4.50" material="mat_steel" contype="1" conaffinity="1"/>')
    add("      <!-- Slotted hot-staging interstage + top steel flange + internal dome -->")
    add('      <geom name="booster_interstage" type="cylinder" fromto="0 0 41.5 0 0 46.3" size="4.53" material="mat_interstage" contype="0" conaffinity="0"/>')
    add('      <geom name="interstage_rim" type="cylinder" fromto="0 0 46.12 0 0 46.35" size="4.58" material="mat_chrome" contype="0" conaffinity="0"/>')
    add('      <geom name="fwd_tank_dome" type="ellipsoid" pos="0 0 41.5" size="4.42 4.42 2.2" material="mat_steel" contype="0" conaffinity="0"/>')
    add("")
    add("      <!-- Aerodynamic +/-X_B COPV Chines & Instrumentation Raceway (clear of +/-Y_B rails) -->")
    add('      <geom name="chine_pos_x" type="capsule" fromto="4.46 0 -24.8 4.46 0 33.5" size="0.34" material="mat_dark_metal" contype="0" conaffinity="0"/>')
    add('      <geom name="chine_neg_x" type="capsule" fromto="-4.46 0 -24.8 -4.46 0 33.5" size="0.34" material="mat_dark_metal" contype="0" conaffinity="0"/>')
    add("")
    add("      <!-- Aft Engine Skirt & Thermal Protection Bulkhead -->")
    add('      <geom name="engine_skirt" type="cylinder" fromto="0 0 -26.4 0 0 -25.0" size="4.51" material="mat_dark_metal" contype="0" conaffinity="0"/>')
    add('      <geom name="aft_heatshield" type="cylinder" fromto="0 0 -26.15 0 0 -25.95" size="4.44" material="mat_dark_metal" contype="0" conaffinity="0"/>')
    add("")
    add("      <!-- 33 Raptor 3 Parabolic Bell Nozzles (20 Outer + 10 Middle + 3 Live-Gimbaled Center) -->")
    for i in range(20):
        ang = 2.0 * math.pi * i / 20.0
        rx, ry = 3.76 * math.cos(ang), 3.76 * math.sin(ang)
        add(f'      <geom name="raptor_outer_{i}" type="mesh" mesh="mesh_raptor_bell" pos="{rx:.3f} {ry:.3f} -26.05" material="mat_nozzle" contype="0" conaffinity="0"/>')
    for i in range(10):
        ang = 2.0 * math.pi * (i + 0.5) / 10.0
        rx, ry = 2.15 * math.cos(ang), 2.15 * math.sin(ang)
        add(f'      <geom name="raptor_mid_{i}" type="mesh" mesh="mesh_raptor_bell" pos="{rx:.3f} {ry:.3f} -26.08" material="mat_nozzle" contype="0" conaffinity="0"/>')
    for i in range(3):
        ang = 2.0 * math.pi * i / 3.0
        rx, ry = 0.80 * math.cos(ang), 0.80 * math.sin(ang)
        add(f'      <geom name="raptor_center_{i}" type="mesh" mesh="mesh_raptor_center" pos="{rx:.3f} {ry:.3f} -26.05" material="mat_nozzle" contype="0" conaffinity="0"/>')
        add(f'      <geom name="raptor_glow_{i}" type="sphere" pos="{rx:.3f} {ry:.3f} -27.45" size="0.48" material="mat_nozzle_hot" contype="0" conaffinity="0"/>')

    add("")
    add("      <!-- Multi-Layer Dynamic Methalox Plume (ordered inner-to-outer for alpha blending) -->")
    add('      <light name="plume_light" pos="0 0 -30.5" directional="false" diffuse="1.00 0.58 0.18" specular="0.80 0.50 0.20" attenuation="1.0 0.006 0.00016" castshadow="false"/>')
    add('      <geom name="plume_core" type="capsule" fromto="0 0 -27.6 0 0 -39.0" size="1.15" material="mat_plume_core" contype="0" conaffinity="0"/>')
    add('      <geom name="plume_mach_0" type="ellipsoid" pos="0 0 -31.0" size="0.95 0.95 1.7" material="mat_plume_mach" contype="0" conaffinity="0"/>')
    add('      <geom name="plume_mach_1" type="ellipsoid" pos="0 0 -35.5" size="0.82 0.82 1.5" material="mat_plume_mach" contype="0" conaffinity="0"/>')
    add('      <geom name="plume_mach_2" type="ellipsoid" pos="0 0 -40.0" size="0.68 0.68 1.3" material="mat_plume_mach" contype="0" conaffinity="0"/>')
    add('      <geom name="raptor_plume" type="capsule" fromto="0 0 -27.8 0 0 -46.0" size="1.95" material="mat_plume_mid" contype="0" conaffinity="0"/>')
    add('      <geom name="plume_outer" type="capsule" fromto="0 0 -28.0 0 0 -52.0" size="2.85" material="mat_plume_outer" contype="0" conaffinity="0"/>')
    add("")
    add("      <!-- TWO PHYSICAL PROTRUDING CATCH PINS on +/-Y_B axis (100% identical collision capsules!) -->")
    add('      <geom name="pin_left" type="capsule" fromto="0 4.35 37.85 0 5.60 37.85" size="0.35" material="mat_pin" contype="1" conaffinity="1"/>')
    add('      <geom name="pin_right" type="capsule" fromto="0 -4.35 37.85 0 -5.60 37.85" size="0.35" material="mat_pin" contype="1" conaffinity="1"/>')
    add('      <geom name="pin_mount_l" type="box" pos="0 4.52 37.85" size="0.72 0.25 0.85" material="mat_dark_metal" contype="0" conaffinity="0"/>')
    add('      <geom name="pin_mount_r" type="box" pos="0 -4.52 37.85" size="0.72 0.25 0.85" material="mat_dark_metal" contype="0" conaffinity="0"/>')
    add("")
    add("      <!-- Four Open-Waffle 3D Titanium Grid Fins (radial +/-45 & +/-135 deg) -->")
    for gi, deg in enumerate([45.0, 135.0, -45.0, -135.0], start=1):
        rad = math.radians(deg)
        gx, gy = 4.50 * math.cos(rad), 4.50 * math.sin(rad)
        add(f'      <geom name="gridfin_{gi}" type="mesh" mesh="mesh_gridfin" pos="{gx:.3f} {gy:.3f} 40.6" euler="0 0 {rad:.5f}" material="mat_gridfin" contype="0" conaffinity="0"/>')
        add(f'      <geom name="gridfin_act_{gi}" type="cylinder" pos="{0.97 * gx:.3f} {0.97 * gy:.3f} 40.6" size="0.52 0.55" material="mat_dark_metal" contype="0" conaffinity="0"/>')

    add("")
    add('      <site name="tvc_gimbal_site" pos="0 0 -26.0" size="0.5"/>')
    add('      <site name="catch_pin_center" pos="0 0 37.5" size="0.5"/>')
    add("    </body>")
    add("  </worldbody>")
    add("")
    add("  <actuator>")
    add('    <position name="act_arm_left" joint="arm_left_hinge" kp="4.0e9" kv="9.0e8" ctrlrange="0.0 0.72"/>')
    add('    <position name="act_arm_right" joint="arm_right_hinge" kp="4.0e9" kv="9.0e8" ctrlrange="-0.72 0.0"/>')
    add("  </actuator>")
    add("</mujoco>")
    add("")

    path.write_text("\n".join(lines), encoding="utf-8")


def build_all_visual_assets(output_dir: Path) -> dict[str, Any]:
    """Build procedural PNG textures, watertight 3D STL meshes, and ``mechazilla_scene.xml`` into ``output_dir``."""
    out = Path(output_dir).resolve()
    tex_dir = out / "textures"
    mesh_dir = out / "meshes"
    scene_xml_path = out / "mechazilla_scene.xml"

    tex_dir.mkdir(parents=True, exist_ok=True)
    mesh_dir.mkdir(parents=True, exist_ok=True)

    textures = [
        tex_dir / "booster_steel.png",
        tex_dir / "interstage_vent.png",
        tex_dir / "starbase_pad.png",
        tex_dir / "gulf_water.png",
        tex_dir / "steel_truss.png",
        tex_dir / "rail_pad.png",
    ]
    build_booster_steel_texture(textures[0])
    build_interstage_vent_texture(textures[1])
    build_starbase_pad_texture(textures[2])
    build_gulf_water_texture(textures[3])
    build_steel_truss_texture(textures[4])
    build_rail_pad_texture(textures[5])

    meshes = [
        mesh_dir / "raptor_bell.stl",
        mesh_dir / "gridfin_waffle.stl",
    ]
    build_raptor_bell_stl(meshes[0])
    build_gridfin_waffle_stl(meshes[1])

    build_mechazilla_scene_xml(scene_xml_path)
    return {
        "output_dir": str(out),
        "scene_xml": str(scene_xml_path),
        "textures": [str(p) for p in textures],
        "meshes": [str(p) for p in meshes],
    }


if __name__ == "__main__":
    from ..config import project_root

    build_all_visual_assets(project_root() / "outputs" / "fullscale" / "generated_assets")
