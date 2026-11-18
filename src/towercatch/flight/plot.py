"""Publication-grade maniplot figures for nominal ablation, disturbed robustness, and payload comparison."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pandas as pd

from .._maniplot import DEFAULT_PRESET, apply_preset, get_maniplot

ACTUAL_MASS_MISMATCH_LOAD_N = -1.8 * 9.81


def _tilt_series_deg(df: pd.DataFrame) -> np.ndarray:
    if "tilt_deg" in df.columns:
        return df["tilt_deg"].to_numpy()
    if "rocket_qx" in df.columns and "rocket_qy" in df.columns:
        cos_tilt = 1.0 - 2.0 * (df["rocket_qx"].to_numpy() ** 2 + df["rocket_qy"].to_numpy() ** 2)
        return np.rad2deg(np.arccos(np.clip(cos_tilt, -1.0, 1.0)))
    return df["att_error_deg"].to_numpy()


def _render_four_panel_suite(
    case_frames: dict[str, pd.DataFrame],
    styles: list[tuple[str, str, str, str, str, float, float]],
    ref_key: str,
    output_path: Path,
    *,
    preset: str,
    panel_c_mode: str,
    mismatch_load_n: float = ACTUAL_MASS_MISMATCH_LOAD_N,
    with_booster: bool = True,
) -> list[Path]:
    mplt = get_maniplot()
    import matplotlib.pyplot as plt

    layout = apply_preset(preset)
    is_cn = preset.lower().strip() == "cn_thesis"

    fig, axes = mplt.subplots(nrows=2, ncols=2, layout=layout, height=5.15)
    ref_df = case_frames[ref_key]

    # (a) 3D 8 字机动俯视 X-Y 轨迹
    ax = axes[0, 0]
    ref_line = ax.plot(
        ref_df["ref_x"],
        ref_df["ref_y"],
        color=mplt.SEMANTIC_COLORS["reference"],
        ls=":",
        lw=1.25,
        label="参考轨迹" if is_cn else "Reference",
    )[0]
    case_handles = []
    for key, cn_lbl, en_lbl, color, ls, lw, alpha in styles:
        df = case_frames[key]
        handle = ax.plot(
            df["com_x"],
            df["com_y"],
            color=color,
            ls=ls,
            lw=lw,
            alpha=alpha,
            label=cn_lbl if is_cn else en_lbl,
        )[0]
        case_handles.append(handle)
    ax.set(
        xlim=(-1.32, 1.28),
        ylim=(-0.95, 0.95),
        xlabel="横向位置 $x$ (m)" if is_cn else "X Position $x$ (m)",
        ylabel="纵向位置 $y$ (m)" if is_cn else "Y Position $y$ (m)",
    )

    # (b) 合成质心位置误差范数
    ax = axes[0, 1]
    for key, _cn, _en, color, ls, lw, alpha in styles:
        df = case_frames[key]
        ax.plot(df["t"], df["pos_error_mm"], color=color, ls=ls, lw=lw, alpha=alpha)
    peak_pos = max(float(case_frames[k]["pos_error_mm"].max()) for k, *_ in styles)
    ax.set(
        xlim=(0.0, float(ref_df["t"].iloc[-1])),
        ylim=(-5.0, max(134.0, peak_pos * 1.12)),
        xlabel="时间 $t$ (s)" if is_cn else "Time $t$ (s)",
        ylabel="质心误差 $\\|\\mathbf{e}_p\\|_2$ (mm)" if is_cn else "CoM Error (mm)",
    )

    # (c) 姿态跟踪误差范数（名义）或 竖向失配外扰力估计（受扰）
    ax = axes[1, 0]
    extra_handles = []
    if panel_c_mode == "attitude":
        for key, _cn, _en, color, ls, lw, alpha in styles:
            df = case_frames[key]
            ax.plot(df["t"], df["att_error_deg"], color=color, ls=ls, lw=lw, alpha=alpha)
        peak_att = max(float(case_frames[k]["att_error_deg"].max()) for k, *_ in styles)
        ax.set(
            xlim=(0.0, float(ref_df["t"].iloc[-1])),
            ylim=(-0.3, max(7.8, peak_att * 1.12)),
            xlabel="时间 $t$ (s)" if is_cn else "Time $t$ (s)",
            ylabel="姿态误差 $\\|\\mathbf{e}_R\\|_2$ ($^\\circ$)" if is_cn else "Attitude Error (deg)",
        )
    else:
        for key, _cn, _en, color, ls, lw, alpha in styles:
            df = case_frames[key]
            ax.plot(df["t"], df["est_df_z_N"], color=color, ls=ls, lw=lw, alpha=alpha)
        cn_truth = f"真实失配载荷 {mismatch_load_n:.1f} N"
        en_truth = f"True Mismatch {mismatch_load_n:.1f} N"
        truth_line = ax.axhline(
            mismatch_load_n,
            color="#475569",
            ls="--",
            lw=1.15,
            label=cn_truth if is_cn else en_truth,
        )
        extra_handles.append(truth_line)
        y_lo = min(-23.0, mismatch_load_n * 1.3) if with_booster else min(-10.5, mismatch_load_n * 1.65)
        y_hi = 3.0 if with_booster else 2.0
        ax.set(
            xlim=(0.0, float(ref_df["t"].iloc[-1])),
            ylim=(y_lo, y_hi),
            xlabel="时间 $t$ (s)" if is_cn else "Time $t$ (s)",
            ylabel="竖向扰动估计 $\\hat{d}_{f,z}$ (N)" if is_cn else "Est. Vertical Dist. (N)",
        )

    # (d) 单旋翼峰值推力与 65 N 饱和包线
    ax = axes[1, 1]
    for key, _cn, _en, color, ls, lw, alpha in styles:
        df = case_frames[key]
        ax.plot(df["t"], df["max_rotor_N"], color=color, ls=ls, lw=lw, alpha=alpha)
    limit_line = ax.axhline(
        65.0,
        color=mplt.SEMANTIC_COLORS["limit"],
        ls="--",
        lw=1.05,
        label="推力上限 65 N" if is_cn else "Limit 65 N",
    )
    thrust_lo = 36.0 if with_booster else 6.0
    ax.set(
        xlim=(0.0, float(ref_df["t"].iloc[-1])),
        ylim=(thrust_lo, 68.5),
        xlabel="时间 $t$ (s)" if is_cn else "Time $t$ (s)",
        ylabel="峰值推力 $\\max T_i$ (N)" if is_cn else "Peak Thrust (N)",
    )

    handles = [ref_line, *case_handles, *extra_handles, limit_line]
    labels = [h.get_label() for h in handles]
    fig.legend(
        handles,
        labels,
        loc="outside upper center",
        ncol=3,
        frameon=True,
        columnspacing=1.1,
        handlelength=1.7,
    )

    mplt.add_panel_labels(axes.ravel(), loc=(-0.18, 1.03))
    saved = mplt.savefig(fig, output_path, formats=("pdf", "png"))
    plt.close(fig)
    return list(saved)


def plot_nominal_ablation(
    case_frames: dict[str, pd.DataFrame],
    output_path: Path,
    *,
    preset: str = DEFAULT_PRESET,
    with_booster: bool = True,
) -> list[Path]:
    """Plot the nominal-environment 3-controller Lemniscate ablation via maniplot."""
    styles = [
        ("Case_1_Nominal_QuasiStatic", "准静态 SE(3)", "Quasi-static SE(3)", "#D55E00", "-.", 1.25, 0.95),
        ("Case_2_Nominal_FlatSE3", "无阻平坦 SE(3)", "Flat SE(3)", "#CC79A7", ":", 1.45, 0.95),
        ("Case_3_Nominal_DragFlatSE3", "计阻平坦 SE(3)", "Drag-Flat SE(3)", "#005596", "-", 1.45, 1.0),
    ]
    return _render_four_panel_suite(
        case_frames,
        styles,
        "Case_3_Nominal_DragFlatSE3",
        output_path,
        preset=preset,
        panel_c_mode="attitude",
        with_booster=with_booster,
    )


def plot_disturbed_robustness(
    case_frames: dict[str, pd.DataFrame],
    output_path: Path,
    *,
    preset: str = DEFAULT_PRESET,
    mismatch_load_n: float = ACTUAL_MASS_MISMATCH_LOAD_N,
    with_booster: bool = True,
) -> list[Path]:
    """Plot the disturbed-environment controller robustness comparison via maniplot."""
    styles = [
        ("Case_5_Disturbed_DragFlatSE3", "计阻平坦 SE(3)", "Drag-Flat SE(3)", "#D55E00", "-.", 1.25, 0.95),
        ("Case_6_Disturbed_AdaptiveSE3", "几何自适应 SE(3)", "Adaptive SE(3)", "#8E44AD", "--", 1.35, 0.95),
        ("Case_7_Disturbed_DOB_SE3", "扰动观测 SE(3)", "DOB SE(3)", "#005596", "-", 1.45, 1.0),
    ]
    return _render_four_panel_suite(
        case_frames,
        styles,
        "Case_7_Disturbed_DOB_SE3",
        output_path,
        preset=preset,
        panel_c_mode="disturbance",
        mismatch_load_n=mismatch_load_n,
        with_booster=with_booster,
    )


def plot_drone_benchmarks(
    case_frames: dict[str, pd.DataFrame],
    out_dir: Path,
    *,
    preset: str = DEFAULT_PRESET,
    mismatch_load_n: float = ACTUAL_MASS_MISMATCH_LOAD_N,
    with_booster: bool = True,
) -> list[Path]:
    """Generate both nominal ablation and disturbed robustness maniplot figures."""
    out_dir = Path(out_dir)
    saved: list[Path] = []
    saved.extend(
        plot_nominal_ablation(
            case_frames,
            out_dir / "nominal_ablation.png",
            preset=preset,
            with_booster=with_booster,
        )
    )
    saved.extend(
        plot_disturbed_robustness(
            case_frames,
            out_dir / "disturbed_robustness.png",
            preset=preset,
            mismatch_load_n=mismatch_load_n,
            with_booster=with_booster,
        )
    )
    return saved


def plot_payload_comparison(
    bare_frames: dict[str, pd.DataFrame],
    booster_frames: dict[str, pd.DataFrame],
    output_path: Path,
    *,
    preset: str = DEFAULT_PRESET,
) -> list[Path]:
    """Plot cross-configuration bare-drone (4 kg) vs booster-carrying (16 kg) disturbed comparison."""
    mplt = get_maniplot()
    import matplotlib.pyplot as plt

    layout = apply_preset(preset)
    is_cn = preset.lower().strip() == "cn_thesis"

    fig, axes = mplt.subplots(nrows=2, ncols=2, layout=layout, height=5.15)
    ref_df = booster_frames["Case_7_Disturbed_DOB_SE3"]

    entries = [
        (
            bare_frames["Case_5_Disturbed_DragFlatSE3"],
            "裸机 4 kg · 无补偿 SE(3)",
            "Bare 4 kg (No Comp.)",
            "#E67E22",
            ":",
            1.45,
        ),
        (
            booster_frames["Case_5_Disturbed_DragFlatSE3"],
            "携箭 16 kg · 无补偿 SE(3)",
            "Booster 16 kg (No Comp.)",
            "#D55E00",
            "-.",
            1.25,
        ),
        (
            bare_frames["Case_7_Disturbed_DOB_SE3"],
            "裸机 4 kg · 扰动观测 SE(3)",
            "Bare 4 kg (DOB)",
            "#009E73",
            "--",
            1.40,
        ),
        (
            booster_frames["Case_7_Disturbed_DOB_SE3"],
            "携箭 16 kg · 扰动观测 SE(3)",
            "Booster 16 kg (DOB)",
            "#005596",
            "-",
            1.45,
        ),
    ]

    ax = axes[0, 0]
    ref_handle = ax.plot(
        ref_df["ref_x"],
        ref_df["ref_y"],
        color=mplt.SEMANTIC_COLORS["reference"],
        ls=":",
        lw=1.25,
        label="参考轨迹" if is_cn else "Reference",
    )[0]
    handles = [ref_handle]
    for df, cn_lbl, en_lbl, color, ls, lw in entries:
        h = ax.plot(
            df["com_x"],
            df["com_y"],
            color=color,
            ls=ls,
            lw=lw,
            label=cn_lbl if is_cn else en_lbl,
        )[0]
        handles.append(h)
    ax.set(
        xlim=(-1.40, 1.30),
        ylim=(-1.05, 1.05),
        xlabel="横向位置 $x$ (m)" if is_cn else "X Position $x$ (m)",
        ylabel="纵向位置 $y$ (m)" if is_cn else "Y Position $y$ (m)",
    )

    ax = axes[0, 1]
    peak_err = 0.0
    for df, _cn, _en, color, ls, lw in entries:
        ax.plot(df["t"], df["pos_error_mm"], color=color, ls=ls, lw=lw)
        peak_err = max(peak_err, float(df["pos_error_mm"].max()))
    ax.set(
        xlim=(0.0, float(ref_df["t"].iloc[-1])),
        ylim=(-8.0, peak_err * 1.12),
        xlabel="时间 $t$ (s)" if is_cn else "Time $t$ (s)",
        ylabel="质心误差 $\\|\\mathbf{e}_p\\|_2$ (mm)" if is_cn else "CoM Error (mm)",
    )

    ax = axes[1, 0]
    peak_tilt = 0.0
    for df, _cn, _en, color, ls, lw in entries:
        tilt = _tilt_series_deg(df)
        ax.plot(df["t"], tilt, color=color, ls=ls, lw=lw)
        peak_tilt = max(peak_tilt, float(tilt.max()))
    ax.set(
        xlim=(0.0, float(ref_df["t"].iloc[-1])),
        ylim=(-0.3, max(7.0, peak_tilt * 1.15)),
        xlabel="时间 $t$ (s)" if is_cn else "Time $t$ (s)",
        ylabel="迎风总倾角 $\\theta_{\\mathrm{tilt}}$ ($^\\circ$)" if is_cn else "Tilt Angle (deg)",
    )

    ax = axes[1, 1]
    for df, _cn, _en, color, ls, lw in entries:
        ax.plot(df["t"], df["max_rotor_N"], color=color, ls=ls, lw=lw)
    limit_handle = ax.axhline(
        65.0,
        color=mplt.SEMANTIC_COLORS["limit"],
        ls="--",
        lw=1.05,
        label="推力上限 65 N" if is_cn else "Limit 65 N",
    )
    handles.append(limit_handle)
    ax.set(
        xlim=(0.0, float(ref_df["t"].iloc[-1])),
        ylim=(6.0, 68.5),
        xlabel="时间 $t$ (s)" if is_cn else "Time $t$ (s)",
        ylabel="峰值推力 $\\max T_i$ (N)" if is_cn else "Peak Thrust (N)",
    )

    fig.legend(
        handles,
        [h.get_label() for h in handles],
        loc="outside upper center",
        ncol=3,
        frameon=True,
        columnspacing=1.0,
        handlelength=1.7,
    )
    mplt.add_panel_labels(axes.ravel(), loc=(-0.18, 1.03))
    saved = mplt.savefig(fig, Path(output_path), formats=("pdf", "png"))
    plt.close(fig)
    return list(saved)
