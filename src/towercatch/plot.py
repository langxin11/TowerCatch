"""单次早期壳体夹持仿真的标准图（遵从 maniplot 出版绘图规范）。"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pandas as pd

from ._maniplot import DEFAULT_PRESET, apply_preset, get_maniplot


def plot_run(
    df: pd.DataFrame,
    meta: dict,
    path: str | Path,
    *,
    preset: str = DEFAULT_PRESET,
) -> Path:
    """绘制五联时序图并同时导出矢量 PDF 与 600 DPI PNG，返回 PNG 路径。"""
    mplt = get_maniplot()
    import matplotlib.pyplot as plt

    layout = apply_preset(preset)
    is_cn = preset.lower().strip() == "cn_thesis"
    t = df["t"].to_numpy()

    fig, ax = mplt.subplots(nrows=5, ncols=1, layout=layout, height=6.6, sharex=True)

    # (a) 接触垫法向力
    ax[0].plot(t, df["touch_l"], color="#005596", lw=1.25, label="$F_{n,L}$")
    ax[0].plot(t, df["touch_r"], color="#D55E00", lw=1.15, ls="-.", label="$F_{n,R}$")
    if "touch_filtered_l" in df:
        ax[0].plot(t, df["touch_filtered_l"], color="#005596", ls=":", lw=1.0, label="$\\hat{F}_{n,L}$")
        ax[0].plot(t, df["touch_filtered_r"], color="#D55E00", ls=":", lw=1.0, label="$\\hat{F}_{n,R}$")
    if df["fdes_l"].notna().any():
        ax[0].plot(
            t,
            df["fdes_l"],
            color=mplt.SEMANTIC_COLORS["reference"],
            ls="--",
            lw=1.0,
            label="$F_d$",
        )
    f_peak = float(max(df["touch_l"].max(), df["touch_r"].max(), 10.0))
    ax[0].set_ylim(-0.08 * f_peak, f_peak * 1.82)
    ax[0].set_ylabel("法向力 $F_n$ (N)" if is_cn else "Pad Force $F_n$ (N)")
    ax[0].legend(loc="upper right", bbox_to_anchor=(0.99, 0.84), ncol=3, columnspacing=0.7)

    # (b) 关节力矩
    ax[1].plot(t, df["tau_l"], color="#005596", lw=1.25, label="$\\tau_L$")
    ax[1].plot(t, df["tau_r"], color="#D55E00", lw=1.15, ls="-.", label="$\\tau_R$")
    lim = meta.get("torque_limit_Nm")
    if lim:
        ax[1].axhline(-lim, color=mplt.SEMANTIC_COLORS["limit"], lw=0.9, ls="--")
        ax[1].axhline(
            lim,
            color=mplt.SEMANTIC_COLORS["limit"],
            lw=0.9,
            ls="--",
            label="$\\pm\\tau_{\\max}$",
        )
    ax[1].set_ylabel("力矩 $\\tau$ (N$\\cdot$m)" if is_cn else "Torque $\\tau$ (N$\\cdot$m)")
    ax[1].legend(loc="upper right", ncol=3, columnspacing=0.8)

    # (c) 关节转角
    ax[2].plot(t, df["q_l"], color="#005596", lw=1.25, label="$q_L$")
    ax[2].plot(t, df["q_r"], color="#D55E00", lw=1.15, ls="-.", label="$q_R$")
    ax[2].plot(
        t,
        df["qref_l"],
        color=mplt.SEMANTIC_COLORS["reference"],
        ls="--",
        lw=0.95,
        label="$q_{\\mathrm{ref},L}$",
    )
    ax[2].set_ylabel("转角 $q$ (rad)" if is_cn else "Angle $q$ (rad)")
    ax[2].legend(loc="upper right", ncol=3, columnspacing=0.8)

    # (d) 箭体位移
    z = df["rocket_z"].to_numpy()
    y = df["rocket_y"].to_numpy()
    ax[3].plot(t, 1000.0 * (z - z[0]), color=mplt.XYZ_COLORS["z"], lw=1.25, label="$\\Delta z$")
    ax[3].plot(t, 1000.0 * (y - y[0]), color=mplt.XYZ_COLORS["y"], lw=1.20, label="$\\Delta y$")
    ax[3].set_ylabel("位移 $\\Delta p$ (mm)" if is_cn else "Disp. $\\Delta p$ (mm)")
    ax[3].legend(loc="lower left", ncol=2, columnspacing=0.9)

    # (e) 吊绳张力
    ax[4].plot(t, df["hoist_T"], color="#009E73", lw=1.35, label="$T_h$")
    ax[4].set_ylabel("张力 $T_h$ (N)" if is_cn else "Hoist $T_h$ (N)")
    ax[4].set_xlabel("时间 $t$ (s)" if is_cn else "Time $t$ (s)")
    ax[4].legend(loc="lower left")

    both_mask = (df["touch_l"].to_numpy() > 1.0) & (df["touch_r"].to_numpy() > 1.0)
    if both_mask.any() and len(t) > 1:
        t_contact = float(t[int(np.flatnonzero(both_mask)[0])])
        if float(t[0]) + 0.05 < t_contact < float(t[-1]) - 0.05:
            phases = [
                (float(t[0]), t_contact, "接近闭合" if is_cn else "Approach"),
                (t_contact, float(t[-1]), "柔顺夹持保持" if is_cn else "Compliant Hold"),
            ]
            mplt.add_task_phases(ax, phases, label_y=0.95)

    mplt.add_panel_labels(ax, loc=(-0.12, 1.02))
    out_path = Path(path)
    mplt.savefig(fig, out_path, formats=("pdf", "png"))
    plt.close(fig)
    return out_path.with_suffix(".png")
