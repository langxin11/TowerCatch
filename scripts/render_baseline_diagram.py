"""Render the 1:1 true-scale top-view diagram of the minimal shell-clamp baseline."""

from __future__ import annotations

import math
from pathlib import Path
import sys

import numpy as np

from towercatch._maniplot import get_maniplot
from towercatch.config import load_config, project_root, resolve_path
from towercatch.mjcf_info import LEFT, RIGHT, parse_mjcf


def _rot(theta: float) -> np.ndarray:
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s], [s, c]])


def _capsule_polygon(p0: np.ndarray, p1: np.ndarray, radius: float, n_arc: int = 24) -> np.ndarray:
    """Build exact 2D stadium/capsule outline between endpoints p0 and p1."""
    d = p1 - p0
    ang = math.atan2(d[1], d[0])
    arc1 = ang + np.linspace(math.pi / 2, 3 * math.pi / 2, n_arc)
    arc2 = ang + np.linspace(-math.pi / 2, math.pi / 2, n_arc)
    pts1 = p0 + radius * np.column_stack((np.cos(arc1), np.sin(arc1)))
    pts2 = p1 + radius * np.column_stack((np.cos(arc2), np.sin(arc2)))
    return np.vstack((pts1, pts2))


def _box_polygon(
    origin: np.ndarray, theta: float, center_local: np.ndarray, half: np.ndarray
) -> np.ndarray:
    cx, cy = center_local
    hx, hy = half
    corners = np.array(
        [
            [cx - hx, cy - hy],
            [cx + hx, cy - hy],
            [cx + hx, cy + hy],
            [cx - hx, cy + hy],
        ]
    )
    return origin + corners @ _rot(theta).T


def _dim_arrow(
    ax,
    x0: float,
    x1: float,
    y: float,
    label: str,
    *,
    text_dy: float = 0.025,
    color: str = "#334155",
) -> None:
    ax.annotate(
        "",
        xy=(x1, y),
        xytext=(x0, y),
        arrowprops=dict(arrowstyle="<->", color=color, lw=1.0, shrinkA=0, shrinkB=0),
        zorder=7,
    )
    ax.text(
        0.5 * (x0 + x1),
        y + text_dy,
        label,
        ha="center",
        va="bottom" if text_dy >= 0 else "top",
        fontsize=8.2,
        color=color,
        bbox=dict(boxstyle="round,pad=0.14", facecolor="white", edgecolor="none", alpha=0.92),
        zorder=8,
    )


def render_diagram(out_dir: Path | None = None) -> list[Path]:
    get_maniplot()
    import matplotlib as mpl
    import matplotlib.patches as mpatches
    import matplotlib.pyplot as plt

    cfg = load_config("configs/baseline.yaml")
    info = parse_mjcf(resolve_path(cfg.model.mjcf))
    root = project_root()
    target_dir = out_dir or (root / "assets" / "diagrams")
    target_dir.mkdir(parents=True, exist_ok=True)

    mpl.rcdefaults()
    mpl.rcParams.update(
        {
            "figure.facecolor": "white",
            "axes.facecolor": "white",
            "savefig.facecolor": "white",
            "svg.fonttype": "none",
            "font.family": "serif",
            "font.serif": ["SimSun", "Microsoft YaHei", "Times New Roman", "DejaVu Serif"],
            "mathtext.fontset": "stix",
            "axes.unicode_minus": False,
        }
    )

    fig, ax = plt.subplots(figsize=(9.6, 5.5))
    ax.set_aspect("equal")
    ax.axis("off")

    # 1. Fixed tower base (pos=(0,0,0.9), half=(0.18, 0.45))
    tower = mpatches.FancyBboxPatch(
        (-0.18, -0.45),
        0.36,
        0.90,
        boxstyle="round,pad=0.0,rounding_size=0.02",
        facecolor="#DCE5EE",
        edgecolor="#334155",
        linewidth=1.5,
        zorder=2,
    )
    ax.add_patch(tower)
    ax.text(
        0.0,
        0.0,
        "简化塔架\n固定支座\n360×900 mm",
        ha="center",
        va="center",
        fontsize=9.2,
        color="#1E293B",
        zorder=3,
    )

    # 2. Rocket cylinder cross-section (centered at X=1.26, Y=0, R=0.125)
    rx, ry = info.rocket_pos[0], info.rocket_pos[1]
    rocket = mpatches.Circle(
        (rx, ry),
        info.rocket_radius,
        facecolor="#F1F5F9",
        edgecolor="#1E293B",
        linewidth=1.8,
        zorder=3,
    )
    ax.add_patch(rocket)
    ax.text(
        rx,
        ry + 0.038,
        "火箭截面",
        ha="center",
        va="center",
        fontsize=8.0,
        color="#1E293B",
        zorder=4,
    )
    ax.text(
        rx,
        ry - 0.030,
        "Ø250 mm\n$X=1.26$ m",
        ha="center",
        va="center",
        fontsize=6.8,
        color="#475569",
        linespacing=1.15,
        zorder=4,
    )

    # 3. Arms & inner pads in OPEN pose (dashed) and PARALLEL pose (solid)
    q_open = info.keyframes["open"][0]
    beam_r = 0.045
    for side in (LEFT, RIGHT):
        arm = info.arms[side]
        hinge = np.array(arm.root[:2])
        theta_open = arm.axis_z * q_open
        rot_open = _rot(theta_open)
        p1_open = hinge + rot_open @ np.array([arm.beam_length, 0.0])
        beam_open = mpatches.Polygon(
            _capsule_polygon(hinge, p1_open, beam_r),
            closed=True,
            facecolor="#EFF6FF",
            edgecolor="#3B82F6",
            linestyle="--",
            linewidth=1.1,
            alpha=0.75,
            zorder=1,
        )
        ax.add_patch(beam_open)
        pad_open = mpatches.Polygon(
            _box_polygon(hinge, theta_open, np.array(arm.pad_pos[:2]), np.array(arm.pad_half[:2])),
            closed=True,
            facecolor="#FDE68A",
            edgecolor="#D97706",
            linestyle="--",
            linewidth=1.0,
            alpha=0.65,
            zorder=2,
        )
        ax.add_patch(pad_open)

        p1_par = hinge + np.array([arm.beam_length, 0.0])
        beam_par = mpatches.Polygon(
            _capsule_polygon(hinge, p1_par, beam_r),
            closed=True,
            facecolor="#DBEAFE",
            edgecolor="#1D4ED8",
            linewidth=1.5,
            zorder=4,
        )
        ax.add_patch(beam_par)
        pad_par = mpatches.Polygon(
            _box_polygon(hinge, 0.0, np.array(arm.pad_pos[:2]), np.array(arm.pad_half[:2])),
            closed=True,
            facecolor="#F59E0B",
            edgecolor="#92400E",
            linewidth=1.2,
            zorder=5,
        )
        ax.add_patch(pad_par)

        joint = mpatches.Circle(
            hinge, 0.050, facecolor="#BFDBFE", edgecolor="#1E3A8A", linewidth=1.3, zorder=6
        )
        ax.add_patch(joint)
        ax.text(
            hinge[0],
            hinge[1],
            r"$M_L$" if side == LEFT else r"$M_R$",
            ha="center",
            va="center",
            fontsize=7.8,
            color="#1E3A8A",
            zorder=7,
        )

        # Closing curved arrow cleanly positioned inboard of the pad region (r = 0.62 m)
        a_start = theta_open * 0.85
        a_end = theta_open * 0.14
        r_arc = 0.62
        p_arc0 = hinge + r_arc * np.array([math.cos(a_start), math.sin(a_start)])
        p_arc1 = hinge + r_arc * np.array([math.cos(a_end), math.sin(a_end)])
        rad_sign = -0.22 if side == LEFT else 0.22
        ax.annotate(
            "",
            xy=p_arc1,
            xytext=p_arc0,
            arrowprops=dict(
                arrowstyle="->,head_width=0.22,head_length=0.32",
                color="#2563EB",
                lw=1.3,
                connectionstyle=f"arc3,rad={rad_sign}",
            ),
            zorder=6,
        )

    # 4. Reference guide lines & 1:1 geometric annotations
    left_arm = info.arms[LEFT]
    pad_x0 = left_arm.root[0] + left_arm.pad_pos[0] - left_arm.pad_half[0]
    pad_x1 = left_arm.root[0] + left_arm.pad_pos[0] + left_arm.pad_half[0]
    beam_end_x = left_arm.root[0] + left_arm.beam_length

    for x_ref, y0, y1 in (
        (left_arm.root[0], -0.49, 0.22),
        (pad_x0, 0.16, 0.35),
        (rx, -0.49, 0.35),
        (pad_x1, 0.16, 0.35),
        (beam_end_x, -0.18, 0.22),
    ):
        ax.plot([x_ref, x_ref], [y0, y1], color="#94A3B8", linestyle=":", linewidth=0.9, zorder=1)

    _dim_arrow(
        ax,
        pad_x0,
        pad_x1,
        0.31,
        "接触垫长 640 mm（余量各 320 mm）",
        text_dy=0.020,
        color="#92400E",
    )
    _dim_arrow(
        ax,
        left_arm.root[0],
        rx,
        -0.46,
        "有效力臂 $L = 1.08$ m（铰轴至接触中心）",
        text_dy=-0.025,
        color="#1E293B",
    )

    ax.text(
        0.58,
        left_arm.root[1],
        "左抱臂 ($L_{\\mathrm{beam}} = 1.45$ m)",
        ha="center",
        va="center",
        fontsize=8.2,
        color="#1E3A8A",
        zorder=6,
    )
    ax.text(
        0.58,
        -left_arm.root[1],
        "右抱臂（对称独立直驱）",
        ha="center",
        va="center",
        fontsize=8.2,
        color="#1E3A8A",
        zorder=6,
    )
    ax.text(
        0.88,
        0.67,
        "虚线：张开姿态 $q=+0.35$ rad\n（单侧净间隙 364 mm）",
        ha="center",
        va="bottom",
        fontsize=8.5,
        color="#2563EB",
    )

    ax.annotate(
        "内侧柔性接触垫\n$640\\times36$ mm，居中于 $X=1.26$ m\n距臂轴末端余量 50 mm",
        xy=(1.46, 0.148),
        xytext=(1.76, 0.24),
        ha="left",
        va="center",
        fontsize=8.2,
        color="#92400E",
        bbox=dict(boxstyle="round,pad=0.25", facecolor="#FFFBEB", edgecolor="#F59E0B", lw=0.9),
        arrowprops=dict(arrowstyle="->", color="#92400E", lw=1.1, connectionstyle="arc3,rad=-0.12"),
        zorder=8,
    )

    ax.annotate(
        "平行姿态 $q=0$\n单侧间隙 5 mm",
        xy=(1.26, -0.128),
        xytext=(1.76, -0.22),
        ha="left",
        va="center",
        fontsize=8.2,
        color="#334155",
        bbox=dict(boxstyle="round,pad=0.22", facecolor="#F8FAFC", edgecolor="#94A3B8", lw=0.8),
        arrowprops=dict(arrowstyle="->", color="#475569", lw=1.0, connectionstyle="arc3,rad=-0.12"),
        zorder=8,
    )

    ox, oy = -0.22, -0.69
    ax.annotate(
        "", xy=(ox + 0.15, oy), xytext=(ox, oy), arrowprops=dict(arrowstyle="->", color="#334155", lw=1.3)
    )
    ax.annotate(
        "", xy=(ox, oy + 0.15), xytext=(ox, oy), arrowprops=dict(arrowstyle="->", color="#334155", lw=1.3)
    )
    ax.text(ox + 0.17, oy, "$+X$", va="center", ha="left", fontsize=8.2, color="#334155")
    ax.text(ox, oy + 0.17, "$+Y$", va="bottom", ha="center", fontsize=8.2, color="#334155")

    ax.text(
        1.06,
        0.92,
        "TowerCatch 早期壳体夹持基线俯视图（1:1 比例）",
        ha="center",
        va="bottom",
        fontsize=12.0,
        color="#0F172A",
    )
    ax.text(
        1.06,
        0.85,
        "按 simulation/mjcf/towercatch_minimal.xml 真实坐标绘制 · 接触垫位于臂内侧中后段，非臂尖末端",
        ha="center",
        va="bottom",
        fontsize=8.5,
        color="#475569",
    )

    ax.set_xlim(-0.30, 2.48)
    ax.set_ylim(-0.79, 0.99)

    svg_path = target_dir / "top_view_baseline.svg"
    png_path = target_dir / "top_view_baseline.png"
    fig.savefig(svg_path, format="svg", bbox_inches="tight", pad_inches=0.06, facecolor="white")
    svg_text = "\n".join(line.rstrip() for line in svg_path.read_text(encoding="utf-8").splitlines()) + "\n"
    svg_path.write_text(svg_text, encoding="utf-8", newline="\n")
    fig.savefig(png_path, format="png", dpi=300, bbox_inches="tight", pad_inches=0.06, facecolor="white")
    plt.close(fig)
    return [svg_path, png_path]


if __name__ == "__main__":
    if "--help" in sys.argv or "-h" in sys.argv:
        print(__doc__)
        raise SystemExit(0)
    for out in render_diagram():
        print(out)
