"""Publication-grade plots for CAD foot-on-rail and quadrotor delivery runs."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pandas as pd

from .._maniplot import DEFAULT_PRESET, apply_preset, get_maniplot


def _extract_macro_phases(
    t: np.ndarray,
    phases: np.ndarray,
    groups: list[tuple[set[str], str]],
) -> list[tuple[float, float, str]]:
    """Build contiguous non-empty time intervals for merged manipulation phases."""
    spans: list[tuple[float, float, str]] = []
    t_end = float(t[-1])
    for idx, (names, label) in enumerate(groups):
        mask = np.isin(phases, list(names))
        if not mask.any():
            continue
        start = float(t[int(np.flatnonzero(mask)[0])])
        end = t_end
        for next_names, _ in groups[idx + 1 :]:
            next_mask = np.isin(phases, list(next_names))
            if next_mask.any():
                end = float(t[int(np.flatnonzero(next_mask)[0])])
                break
        if end > start:
            spans.append((start, end, label))
    if spans:
        spans[0] = (float(t[0]), spans[0][1], spans[0][2])
        spans[-1] = (spans[-1][0], t_end, spans[-1][2])
    return spans


def plot_cad_forces(
    csv_path: Path,
    output_path: Path,
    *,
    export_pdf: bool = True,
    preset: str = DEFAULT_PRESET,
) -> list[Path]:
    """Plot hoist-assisted foot-on-rail reaction forces and 1-Euro impact detail."""
    mplt = get_maniplot()
    import matplotlib.pyplot as plt

    layout = apply_preset(preset)
    is_cn = preset.lower().strip() == "cn_thesis"

    frame = pd.read_csv(csv_path, encoding="utf-8-sig")
    d = {name: frame[name].to_numpy() for name in frame.columns}
    t = d["t"]
    left, right, hoist = (d[k] for k in ("support_l_N", "support_r_N", "hoist_T"))
    contact = np.flatnonzero((left > 1) & (right > 1))
    if not len(contact):
        raise ValueError("Trajectory has no bilateral support contact")
    tc = float(t[contact[0]])
    weight = float(hoist[0])
    phases = d["phase"]

    fig, axes = mplt.subplots(
        nrows=2,
        ncols=1,
        layout=layout,
        height=4.5,
        gridspec_kw={"height_ratios": [1.15, 1.0]},
    )

    blue, orange = "#005596", "#D55E00"
    ax = axes[0]
    ax.plot(t, left, color=blue, lw=1.35, label="左轨反力 $F_{z,L}$" if is_cn else "Left rail $F_{z,L}$")
    ax.plot(
        t,
        right,
        color=orange,
        lw=1.15,
        ls="-.",
        label="右轨反力 $F_{z,R}$" if is_cn else "Right rail $F_{z,R}$",
    )
    ax.plot(t, hoist, color="#009E73", lw=1.45, label="吊绳张力 $T_h$" if is_cn else "Hoist $T_h$")
    ax.axhline(
        weight,
        color=mplt.SEMANTIC_COLORS["reference"],
        ls="--",
        lw=1.0,
        label=f"总重 $mg={weight:.2f}$ N" if is_cn else f"Weight $mg={weight:.2f}$ N",
    )

    peak_top = float(max(left.max(), right.max(), weight))
    ax.set(
        xlim=(float(t[0]), float(t[-1])),
        ylim=(-0.05 * peak_top, peak_top * 1.24),
        xlabel="时间 $t$ (s)" if is_cn else "Time $t$ (s)",
        ylabel="竖向力 $F_z, T_h$ (N)" if is_cn else "Vertical Force $F_z, T_h$ (N)",
    )
    phase_groups = [
        ({"approach", "closing", "descent"}, "进近闭合" if is_cn else "Approach & Close"),
        ({"seating", "transfer"}, "落座卸载" if is_cn else "Seat & Unload"),
        ({"hold"}, "双轨保持" if is_cn else "Rail Hold"),
    ]
    spans = _extract_macro_phases(t, phases, phase_groups)
    if spans:
        mplt.add_task_phases([ax], spans, label_y=0.95)
    ax.legend(loc="upper right", bbox_to_anchor=(0.99, 0.83), ncol=2, columnspacing=0.8)

    ax = axes[1]
    window = (t >= tc - 0.025) & (t <= tc + 0.15)
    if not window.any():
        window = np.ones_like(t, dtype=bool)
    milliseconds = (t[window] - tc) * 1000.0
    for side_cn, side_en, raw, filt_key, color in (
        ("左轨", "Left", left, "filtered_support_l_N", blue),
        ("右轨", "Right", right, "filtered_support_r_N", orange),
    ):
        s_lbl = side_cn if is_cn else side_en
        ax.plot(
            milliseconds,
            raw[window],
            color=color,
            lw=1.0,
            alpha=0.55,
            label=f"{s_lbl}原始" if is_cn else f"{s_lbl} raw",
        )
        ax.plot(
            milliseconds,
            d[filt_key][window],
            color=color,
            lw=1.7,
            ls="--",
            label=f"{s_lbl}滤波" if is_cn else f"{s_lbl} 1-Euro",
        )
    ax.axvline(0.0, color="#64748B", ls=":", lw=0.9)
    impact_peak = float(max(left[window].max(), right[window].max(), 10.0))
    ax.set(
        xlim=(float(milliseconds[0]), float(milliseconds[-1])),
        ylim=(-0.06 * impact_peak, impact_peak * 1.18),
        xlabel=(
            f"相对双侧接触时刻 $\\Delta t$ (ms) ($t_c={tc:.3f}$ s)"
            if is_cn
            else f"Time from Contact $\\Delta t$ (ms) ($t_c={tc:.3f}$ s)"
        ),
        ylabel="轨面反力 $F_z$ (N)" if is_cn else "Rail Reaction $F_z$ (N)",
    )
    ax.legend(loc="upper right", ncol=2, columnspacing=0.8)

    mplt.add_panel_labels(axes, loc=(-0.12, 1.03))
    formats = ("pdf", "png") if export_pdf else ("png",)
    saved = mplt.savefig(fig, output_path, formats=formats)
    plt.close(fig)
    return list(saved)


def plot_drone_catch(
    csv_path: Path,
    output_path: Path,
    *,
    preset: str = DEFAULT_PRESET,
) -> list[Path]:
    """Plot quadrotor trajectory tracking, rotor thrust allocation, and rail transfer."""
    mplt = get_maniplot()
    import matplotlib.pyplot as plt

    layout = apply_preset(preset)
    is_cn = preset.lower().strip() == "cn_thesis"

    frame = pd.read_csv(csv_path, encoding="utf-8-sig")
    t = frame["t"].to_numpy()
    phases = frame["phase"].to_numpy()
    seat_xy = frame[["ref_x", "ref_y"]].iloc[-1].to_numpy()
    r_xy = np.linalg.norm(frame[["rocket_x", "rocket_y"]].to_numpy() - seat_xy, axis=1)
    ref_z = frame["ref_z"].to_numpy()
    actual_z = frame["rocket_z"].to_numpy()
    total_thrust = frame["drone_thrust_N"].to_numpy()
    left = frame["support_l_N"].to_numpy()
    right = frame["support_r_N"].to_numpy()

    hold_rows = frame[frame["phase"] == "hold"]
    if len(hold_rows):
        weight_est = float((hold_rows["support_l_N"] + hold_rows["support_r_N"]).mean())
    else:
        weight_est = 16.0 * 9.81

    fig, axes = mplt.subplots(nrows=3, ncols=1, layout=layout, height=5.5, sharex=True)

    # (a) 位置与水平距跟踪
    ax = axes[0]
    ax.plot(
        t,
        ref_z,
        color=mplt.SEMANTIC_COLORS["reference"],
        ls="--",
        lw=1.1,
        label="参考高度 $z_{\\mathrm{ref}}$" if is_cn else "Ref. $z_{\\mathrm{ref}}$",
    )
    ax.plot(t, actual_z, color="#005596", lw=1.35, label="实测高度 $z$" if is_cn else "Actual $z$")
    ax.plot(t, r_xy, color="#D55E00", lw=1.25, label="水平距 $r_{xy}$" if is_cn else "Offset $r_{xy}$")
    pos_hi = float(max(ref_z.max(), actual_z.max(), r_xy.max()))
    ax.set_ylim(-0.2, pos_hi * 1.26)
    ax.set_ylabel("高度 / 水平距 (m)" if is_cn else "Pos. / Offset (m)")
    ax.legend(loc="upper right", bbox_to_anchor=(0.99, 0.82), ncol=3, columnspacing=0.8)

    # (b) 四旋翼推力分配
    ax = axes[1]
    rotor_colors = ("#1F4E78", "#D55E00", "#009E73", "#8E44AD")
    for idx, color in enumerate(rotor_colors, 1):
        ax.plot(t, frame[f"rotor_{idx}_N"].to_numpy(), color=color, lw=1.15, label=f"$T_{idx}$")
    ax.axhline(
        65.0,
        color=mplt.SEMANTIC_COLORS["limit"],
        ls="--",
        lw=1.0,
        label="推力上限 $T_{\\max}$" if is_cn else "Limit $T_{\\max}$",
    )
    ax.set_ylim(-4.0, 96.0)
    ax.set_ylabel("单旋翼推力 $T_i$ (N)" if is_cn else "Rotor Thrust $T_i$ (N)")
    ax.legend(loc="upper right", bbox_to_anchor=(0.99, 0.98), ncol=3, columnspacing=0.8)

    # (c) 载荷转移与双轨承载
    ax = axes[2]
    ax.plot(
        t,
        total_thrust,
        color="#009E73",
        lw=1.35,
        label="总推力 $\\sum T_i$" if is_cn else "Thrust $\\sum T_i$",
    )
    ax.plot(t, left, color="#005596", lw=1.35, label="左轨 $F_{z,L}$" if is_cn else "Left $F_{z,L}$")
    ax.plot(
        t,
        right,
        color="#D55E00",
        lw=1.20,
        ls="-.",
        label="右轨 $F_{z,R}$" if is_cn else "Right $F_{z,R}$",
    )
    ax.axhline(
        weight_est,
        color=mplt.SEMANTIC_COLORS["reference"],
        ls="--",
        lw=1.0,
        label=f"总重 {weight_est:.1f} N" if is_cn else f"Weight {weight_est:.1f} N",
    )
    force_hi = float(max(weight_est, total_thrust.max(), left.max(), right.max()))
    ax.set_ylim(-8.0, force_hi * 1.48)
    ax.set_xlim(float(t[0]), float(t[-1]))
    ax.set_ylabel("竖向力 $F_z, T$ (N)" if is_cn else "Force $F_z, T$ (N)")
    ax.set_xlabel("时间 $t$ (s)" if is_cn else "Time $t$ (s)")
    ax.legend(loc="upper right", bbox_to_anchor=(0.99, 0.98), ncol=2, columnspacing=0.8)

    phase_groups = [
        ({"approach"}, "斜向进近" if is_cn else "Approach"),
        ({"hover", "closing"}, "悬停闭臂" if is_cn else "Hover & Close"),
        ({"descent"}, "竖直缓降" if is_cn else "Descent"),
        ({"seating", "transfer", "hold"}, "卸载保持" if is_cn else "Unload & Hold"),
    ]
    spans = _extract_macro_phases(t, phases, phase_groups)
    if spans:
        mplt.add_task_phases(axes, spans, label_y=0.95)

    mplt.add_panel_labels(axes, loc=(-0.12, 1.03))
    saved = mplt.savefig(fig, output_path, formats=("pdf", "png"))
    plt.close(fig)
    return list(saved)
