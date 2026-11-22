"""Publication-grade IEEE & Chinese Thesis plotting for full-scale 6-DOF Mechazilla catch.

Uses ``towercatch._maniplot`` bridge so plotting works identically with or without an
external ``maniplot`` checkout.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Dict, List

import numpy as np

from .._maniplot import get_maniplot
from .catch import load_catch_trajectory
from .guidance import load_scvx_solution

FULLSCALE_PLOT_PRESETS = ("ieee", "cn_thesis", "both")


def plot_ieee_6dof_overview(scvx: Dict, mj: Dict, out_dir: Path, *, mplt: Any = None) -> List[Path]:
    """Figure 1: IEEE Double-Column (7.16 in) 3-Panel Overview (PDF + 600 DPI PNG)."""
    import matplotlib.pyplot as plt

    mplt = mplt if mplt is not None else get_maniplot()
    mplt.use_style("ieee")

    out = Path(out_dir).resolve()
    out.mkdir(parents=True, exist_ok=True)

    fig = plt.figure(figsize=mplt.get_figsize("ieee_double", height=2.55), constrained_layout=False)
    ax_conv = fig.add_axes([0.078, 0.18, 0.215, 0.69])
    ax_att = fig.add_axes([0.415, 0.18, 0.220, 0.69])
    ax3d = fig.add_axes([0.665, 0.10, 0.315, 0.80], projection="3d")

    h = mj["history"]
    t_mj = np.array([r["t"] for r in h])
    r_pin_mj = np.array([r["r_pin"] for r in h])
    R_mj = np.array([r["R"] for r in h])
    euler_mj = np.array([r["euler_deg"] for r in h])
    gimbal_mj = np.array([r["gimbal_deg"] for r in h])

    # --- Panel (a): 6-DOF SCvx Convex Optimization Convergence ---
    iters = np.array([r["iter"] for r in scvx["iter_log"]])
    defects = np.array([max(r["true_defect_l1"], 1e-12) for r in scvx["iter_log"]])
    vc_l1 = np.array([max(r["vc_l1"], 1e-14) for r in scvx["iter_log"]])
    fuels_t = np.array([r["fuel_kg"] / 1e3 for r in scvx["iter_log"]])

    l1 = ax_conv.semilogy(
        iters, defects, "-o", color=mplt.XYZ_COLORS["z"], markersize=3.5, label=r"Defect $\|\Delta\|_1$"
    )
    l2 = ax_conv.semilogy(
        iters, vc_l1, "--s", color=mplt.XYZ_COLORS["x"], markersize=3.2, label=r"Virt. Ctrl $\|\nu\|_1$"
    )
    ax_conv.axhline(1e-3, color=mplt.SEMANTIC_COLORS["limit"], linestyle=":", linewidth=0.9)
    ax_conv.set_xlabel("SCvx Iteration $k$")
    ax_conv.set_ylabel("Residual Norm (log)")
    ax_conv.set_xticks(iters)
    ax_conv.set_ylim(1e-15, 2.5)
    ax_conv.set_title("(a) 6-DoF SCvx Convergence", fontweight="bold")

    ax_fuel = ax_conv.twinx()
    l3 = ax_fuel.plot(
        iters,
        fuels_t,
        "-^",
        color=mplt.XYZ_COLORS["y"],
        markersize=3.2,
        linewidth=1.1,
        label="6-DoF Fuel (t)",
    )
    l4 = [
        ax_fuel.axhline(
            scvx["lcvx_fuel_kg"] / 1e3,
            color=mplt.SEMANTIC_COLORS["reference"],
            linestyle="--",
            linewidth=0.85,
            label="LCvx Lower Bnd",
        )
    ]
    ax_fuel.set_ylabel("Propellant (t)", color=mplt.XYZ_COLORS["y"])
    ax_fuel.tick_params(axis="y", colors=mplt.XYZ_COLORS["y"])
    ymin_f = min(scvx["lcvx_fuel_kg"], float(np.min(fuels_t) * 1e3)) / 1e3 - 0.25
    ymax_f = max(float(np.max(fuels_t)), scvx["lcvx_fuel_kg"] / 1e3) + 0.55
    ax_fuel.set_ylim(ymin_f, ymax_f)

    lines_all = l1 + l2 + l3 + l4
    labels_all = [ln.get_label() for ln in lines_all]
    ax_conv.legend(lines_all, labels_all, loc="lower right", fontsize=5.7, framealpha=0.92, handlelength=1.35)

    # --- Panel (b): 6-DoF Euler Attitude & +/-15 deg TVC Gimbal ---
    ax_att.plot(t_mj, euler_mj[:, 0], color=mplt.XYZ_COLORS["x"], label=r"Roll $\phi$")
    ax_att.plot(t_mj, euler_mj[:, 1], color=mplt.XYZ_COLORS["y"], label=r"Pitch $\theta$")
    ax_att.plot(t_mj, euler_mj[:, 2], color=mplt.XYZ_COLORS["z"], label=r"Yaw $\psi$")
    ax_att.plot(
        t_mj,
        gimbal_mj,
        color=mplt.SEMANTIC_COLORS["reference"],
        linestyle="--",
        linewidth=1.1,
        label=r"TVC $|\delta|$",
    )
    ax_att.axhline(
        15.0, color=mplt.SEMANTIC_COLORS["limit"], linestyle="-.", linewidth=0.9, label=r"Limit $15^\circ$"
    )
    if mj.get("latch_time_s") is not None:
        ax_att.axvline(mj["latch_time_s"], color="#64748B", linestyle=":", linewidth=0.85)
    ax_att.set_xlabel("Time $t$ (s)")
    ax_att.set_ylabel("Angle (deg)")
    ax_att.set_ylim(-14.5, 17.8)
    ax_att.set_title("(b) Attitude & Electric TVC", fontweight="bold")
    ax_att.legend(
        loc="lower right", ncol=2, fontsize=5.8, framealpha=0.90, columnspacing=0.7, handlelength=1.3
    )

    # --- Panel (c): 3D Trajectory with 6-DoF Orientation Triads & Floor Projection ---
    step_triad = max(1, len(r_pin_mj) // 6)
    mplt.plot_3d_trajectory(
        ax3d,
        {"MuJoCo 6-DoF": r_pin_mj},
        reference=scvx["r_pin"],
        rotation_matrices=R_mj,
        triad_step=step_triad,
        triad_scale=11.0,
        project_xy_z=0.0,
        start_label="Start",
        goal_label="Catch",
    )
    ax3d.plot([-16, -16], [0, 0], [0, 146], color="#475569", linewidth=2.4, alpha=0.85, label="OLIT Tower")
    ax3d.set_xlabel("$X$ (m)", labelpad=-1)
    ax3d.set_ylabel("$Y$ (m)", labelpad=-1)
    ax3d.set_zlabel("$Z$ (m)", labelpad=0)
    ax3d.set_xlim(-22, 74)
    ax3d.set_ylim(-14, 30)
    ax3d.set_zlim(0, 460)
    ax3d.view_init(elev=22, azim=-50)
    ax3d.set_title("(c) 3D Catch Trajectory & Frames", fontweight="bold", pad=4)
    ax3d.legend(loc="upper left", fontsize=5.8, framealpha=0.88, handlelength=1.3)

    saved = list(mplt.savefig(fig, out / "fig1_ieee_6dof_overview"))
    plt.close(fig)
    return saved


def plot_cn_thesis_catch_phases(scvx: Dict, mj: Dict, out_dir: Path, *, mplt: Any = None) -> List[Path]:
    """Figure 2: Chinese Master's Thesis Full-Width (5.80 in) Stacked Phase-Shaded Telemetry."""
    import matplotlib.pyplot as plt

    mplt = mplt if mplt is not None else get_maniplot()
    mplt.use_style("cn_thesis")

    out = Path(out_dir).resolve()
    out.mkdir(parents=True, exist_ok=True)

    h = mj["history"]
    t = np.array([r["t"] for r in h])
    r_pin = np.array([r["r_pin"] for r in h])
    T_mn = np.array([r["T_norm_mn"] for r in h])
    f_l_mn = np.array([r["pin_left_force_mn"] for r in h])
    f_r_mn = np.array([r["pin_right_force_mn"] for r in h])
    s_l_cm = np.array([r["rail_left_stroke_m"] * 100.0 for r in h])
    s_r_cm = np.array([r["rail_right_stroke_m"] * 100.0 for r in h])
    arm_deg = np.array([r["arm_left_deg"] for r in h])

    tf = float(scvx["tf"])
    err_xyz = np.zeros_like(r_pin)
    t_grid = scvx["t"]
    for idx, ti in enumerate(t):
        if ti <= tf:
            j = max(0, min(len(t_grid) - 2, int(np.searchsorted(t_grid, ti)) - 1))
            a = float((ti - t_grid[j]) / max(t_grid[j + 1] - t_grid[j], 1e-9))
            ref_pin = (1.0 - a) * scvx["r_pin"][j] + a * scvx["r_pin"][j + 1]
        else:
            ref_pin = np.array([0.0, 0.0, 110.0])
        err_xyz[idx] = r_pin[idx] - ref_pin

    t_funnel = (
        float(t[np.argmax(arm_deg < arm_deg[0] - 1.5)])
        if np.any(arm_deg < arm_deg[0] - 1.5)
        else tf * 0.60
    )
    t_latch = float(mj.get("latch_time_s") or tf)
    t_end = float(t[-1])

    fig, axes = mplt.subplots(nrows=3, ncols=1, layout="thesis_full", height=5.85, sharex=True)

    axes[0].plot(t, err_xyz[:, 0], color=mplt.XYZ_COLORS["x"], label="纵向误差 $e_x$")
    axes[0].plot(t, err_xyz[:, 1], color=mplt.XYZ_COLORS["y"], label="横向误差 $e_y$")
    axes[0].plot(t, err_xyz[:, 2], color=mplt.XYZ_COLORS["z"], label="垂向误差 $e_z$")
    axes[0].axhline(0.0, color="#64748B", linestyle=":", linewidth=0.8)
    axes[0].set_ylabel("挂耳跟踪误差 (m)")
    axes[0].set_ylim(-2.4, 2.8)
    axes[0].legend(loc="lower left", ncol=3, framealpha=0.92)

    axes[1].plot(
        t,
        T_mn,
        color=mplt.SEMANTIC_COLORS["reference"],
        linestyle="--",
        linewidth=1.35,
        label="猛禽总推力 $T$",
    )
    axes[1].plot(t, f_l_mn, color=mplt.XYZ_COLORS["x"], linewidth=1.35, label="左挂耳接触力 $F_{L}$")
    axes[1].plot(t, f_r_mn, color=mplt.XYZ_COLORS["z"], linewidth=1.35, label="右挂耳接触力 $F_{R}$")
    axes[1].plot(
        t, f_l_mn + f_r_mn, color=mplt.XYZ_COLORS["y"], linewidth=1.5, label="滑轨总承重 $F_{L}+F_{R}$"
    )
    axes[1].set_ylabel("推力 / 接触力 (MN)")
    axes[1].set_ylim(-0.3, max(float(np.max(T_mn)), 6.6) + 1.2)
    axes[1].legend(loc="upper left", ncol=2, framealpha=0.92)

    axes[2].plot(t, s_l_cm, color=mplt.XYZ_COLORS["x"], linewidth=1.5, label="左滑轨缓冲行程 $s_L$")
    axes[2].plot(
        t,
        s_r_cm,
        color=mplt.XYZ_COLORS["z"],
        linestyle="-.",
        linewidth=1.4,
        label="右滑轨缓冲行程 $s_R$",
    )
    axes[2].axhline(
        95.0, color=mplt.SEMANTIC_COLORS["limit"], linestyle="--", linewidth=1.0, label="液压行程上限 (95 cm)"
    )
    axes[2].set_xlabel("仿真时间 $t$ (s)")
    axes[2].set_ylabel("滑轨压缩行程 (cm)")
    axes[2].set_ylim(-4.0, 108.0)

    ax_arm = axes[2].twinx()
    ax_arm.plot(
        t,
        arm_deg,
        color="#64748B",
        linestyle=":",
        linewidth=1.25,
        label="机械臂张角 $\\phi_{\\mathrm{arm}}$",
    )
    ax_arm.set_ylabel("机械臂张角 (°)", color="#475569")
    ax_arm.tick_params(axis="y", colors="#475569")
    ax_arm.set_ylim(-3.0, 38.0)

    h1, lb1 = axes[2].get_legend_handles_labels()
    h2, lb2 = ax_arm.get_legend_handles_labels()
    axes[2].legend(h1 + h2, lb1 + lb2, loc="center left", ncol=2, framealpha=0.92)

    mplt.add_task_phases(
        axes,
        [
            (0.0, t_funnel, "I. 凸优化进场"),
            (t_funnel, t_latch, "II. 双臂合拢"),
            (t_latch, t_end, "III. 触轨关机与阻尼承重"),
        ],
        label_y=0.94,
    )
    mplt.add_panel_labels(axes, loc=(-0.09, 1.02))
    axes[2].set_xlim(0.0, t_end)

    saved = list(mplt.savefig(fig, out / "fig2_cn_thesis_catch_phases"))
    plt.close(fig)
    return saved


def plot_from_run_dir(
    run_dir: Path,
    out_dir: Path | None = None,
    *,
    preset: str = "both",
    mplt: Any = None,
) -> List[Path]:
    """Generate IEEE and/or Chinese Thesis figures from a persisted 6-DOF run directory."""
    key = preset.lower().strip()
    if key not in FULLSCALE_PLOT_PRESETS:
        raise ValueError(f"Unsupported preset {preset!r}; choose from {FULLSCALE_PLOT_PRESETS}")

    src_dir = Path(run_dir).resolve()
    dst_dir = Path(out_dir).resolve() if out_dir is not None else src_dir
    scvx = load_scvx_solution(src_dir)
    history = load_catch_trajectory(src_dir)
    summary_path = src_dir / "mujoco_6dof_summary.json"
    summary = json.loads(summary_path.read_text(encoding="utf-8")) if summary_path.is_file() else {}
    mj = dict(summary.get("mujoco_6dof_catch", {}))
    mj["history"] = history

    saved: List[Path] = []
    if key in ("ieee", "both"):
        saved.extend(plot_ieee_6dof_overview(scvx, mj, dst_dir, mplt=mplt))
    if key in ("cn_thesis", "both"):
        saved.extend(plot_cn_thesis_catch_phases(scvx, mj, dst_dir, mplt=mplt))
    return saved
