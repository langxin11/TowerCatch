"""单次运行的标准图：所有子图带单位，标题带工况与关键参数
（见 docs/legacy_shell_clamp/validation_plan.md 验收条件）。

图中用英文标签，避免 matplotlib 默认字体缺 CJK 字形导致方框。
"""

from __future__ import annotations

import warnings
from pathlib import Path

import pandas as pd


def plot_run(df: pd.DataFrame, meta: dict, path: str | Path) -> Path:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = df["t"].to_numpy()
    fig, ax = plt.subplots(5, 1, figsize=(9, 11), sharex=True)

    ax[0].plot(t, df["touch_l"], label="touch left")
    ax[0].plot(t, df["touch_r"], label="touch right")
    if "touch_filtered_l" in df:
        ax[0].plot(t, df["touch_filtered_l"], "--", lw=0.9, label="filtered left")
        ax[0].plot(t, df["touch_filtered_r"], "--", lw=0.9, label="filtered right")
    if df["fdes_l"].notna().any():
        ax[0].plot(t, df["fdes_l"], "k--", lw=0.8, label="F desired")
    ax[0].set_ylabel("pad normal force [N]")

    ax[1].plot(t, df["tau_l"], label="tau left")
    ax[1].plot(t, df["tau_r"], label="tau right")
    lim = meta.get("torque_limit_Nm")
    if lim:
        ax[1].axhline(-lim, color="r", lw=0.6, ls=":")
        ax[1].axhline(lim, color="r", lw=0.6, ls=":", label="torque limit")
    ax[1].set_ylabel("motor torque [N m]")

    ax[2].plot(t, df["q_l"], label="q left")
    ax[2].plot(t, df["q_r"], "--", label="q right")
    ax[2].plot(t, df["qref_l"], ":", lw=0.9, label="q ref left")
    ax[2].set_ylabel("joint angle [rad] (+ = open)")

    z = df["rocket_z"].to_numpy()
    y = df["rocket_y"].to_numpy()
    ax[3].plot(t, 1000 * (z - z[0]), label="rocket z drop (neg = slip)")
    ax[3].plot(t, 1000 * (y - y[0]), label="rocket y offset")
    ax[3].set_ylabel("rocket displacement [mm]")

    ax[4].plot(t, df["hoist_T"], label="hoist tension")
    ax[4].set_ylabel("hoist tension [N]")
    ax[4].set_xlabel("time [s]")

    for a in ax:
        a.grid(alpha=0.3)
        a.legend(loc="best", fontsize=8)

    title = (f"{meta.get('label', '')} | controller={meta.get('controller')} | plant={meta.get('plant')}\n"
             f"kp={meta.get('kp')}  F*={meta.get('force_target_N')} N  mu={meta.get('mu_eff')}  "
             f"transfer={meta.get('transfer_fraction')}  dt={meta.get('dt')} s")
    if meta.get("plant") == "toy":
        title += "\nTOY PLANT: pipeline check only, not physical"
    fig.suptitle(title, fontsize=10)
    with warnings.catch_warnings():
        warnings.filterwarnings("ignore", message=".*The figure layout has changed.*")
        fig.tight_layout(rect=(0, 0, 1, 0.95))
    path = Path(path)
    fig.savefig(path, dpi=130)
    plt.close(fig)
    return path
