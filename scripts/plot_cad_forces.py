"""Plot the CAD pin-on-rail run without resimulation or refiltering.

Run from the project root: uv run python scripts/plot_cad_forces.py
Uses only repository dependencies. Add --pdf to also export a vector PDF.
"""

from pathlib import Path
import argparse
import numpy as np
import pandas as pd
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


def plot_cad_forces(csv_path: Path, output_path: Path, *, export_pdf: bool = False) -> None:
    frame = pd.read_csv(csv_path, encoding="utf-8-sig")
    d = {name: frame[name].to_numpy() for name in frame.columns}
    t = d["t"]
    left, right, hoist = (d[k] for k in ("support_l_N", "support_r_N", "hoist_T"))
    contact = np.flatnonzero((left > 1) & (right > 1))
    if not len(contact):
        raise ValueError("Trajectory has no bilateral support contact")
    tc = t[contact[0]]
    weight = float(hoist[0])
    phases = d["phase"]
    transfer = np.flatnonzero(phases == "transfer")
    complete = (
        np.flatnonzero((hoist <= 1e-5) & (t >= t[transfer[0]])) if len(transfer) else np.array([], dtype=int)
    )

    with plt.rc_context(
        {
            "font.family": "sans-serif",
            "font.sans-serif": ["Arial", "DejaVu Sans"],
            "figure.facecolor": "white",
            "axes.facecolor": "white",
            "axes.spines.top": False,
            "axes.spines.right": False,
            "pdf.fonttype": 42,
            "ps.fonttype": 42,
            "font.size": 11,
            "axes.labelsize": 11,
            "axes.titlesize": 12,
            "legend.fontsize": 9,
            "xtick.labelsize": 10,
            "ytick.labelsize": 10,
        }
    ):
        fig, axes = plt.subplots(
            2, 1, figsize=(9, 7.1), constrained_layout=True, gridspec_kw={"height_ratios": [1.1, 1]}
        )
        blue, orange = "#005596", "#D55E00"
        ax = axes[0]
        ax.plot(t, left, color=blue, lw=1.35, label="Left rail: raw $F_z$")
        ax.plot(t, right, color=orange, lw=1.15, label="Right rail: raw $F_z$")
        ax.plot(t, hoist, color="#009E73", lw=1.7, label="Hoist tension")
        ax.axhline(weight, color="#111827", ls="--", lw=1.1, label=f"Weight = {weight:.2f} N")
        if len(transfer) and len(complete):
            ax.axvspan(t[transfer[0]], t[complete[0]], color="#E6EEF2", zorder=-2)
            ax.text(
                (t[transfer[0]] + t[complete[0]]) / 2,
                max(left.max(), right.max()) * 0.79,
                "Load transfer",
                ha="center",
                fontsize=10,
            )
        ax.set(
            xlim=(t[0], t[-1]),
            ylim=(-8, max(left.max(), right.max()) * 1.1),
            xlabel="Time (s)",
            ylabel="Vertical reaction / tension (N)",
            title="Full run: pins seat on rails, then hoist unloads",
        )
        ax.legend(loc="upper right", frameon=True)
        ax = axes[1]
        window = (t >= tc - 0.025) & (t <= tc + 0.15)
        milliseconds = (t[window] - tc) * 1000
        for side, raw, color in (("Left", left, blue), ("Right", right, orange)):
            ax.plot(milliseconds, raw[window], color=color, lw=1.0, alpha=0.6, label=f"{side}: raw")
            ax.plot(
                milliseconds,
                d[f"filtered_support_{side[0].lower()}_N"][window],
                color=color,
                lw=2.1,
                ls="--",
                label=f"{side}: 1 euro filtered",
            )
        ax.axvline(0, color="#777777", ls=":", lw=1)
        ax.set(
            xlabel=f"Time from bilateral contact at {tc:.3f} s (ms)",
            ylabel="Rail vertical reaction (N)",
            title="Impact detail: raw peak retained; filtered signal smooths the transient",
        )
        ax.legend(loc="upper right", ncol=2, frameon=True)
        for ax in axes:
            ax.grid(alpha=0.18)
        for ax, label in zip(axes, ["(a)", "(b)"]):
            ax.text(
                -0.075,
                1.01,
                label,
                transform=ax.transAxes,
                fontweight="bold",
                fontsize=12.5,
                va="bottom",
                ha="right",
            )
        fig.suptitle("CAD pin-on-rail catch | recorded reaction forces", fontsize=15, fontweight="bold")
        output_path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(output_path, dpi=600, bbox_inches="tight", pad_inches=0.06, facecolor="white")
        if export_pdf:
            fig.savefig(
                output_path.with_suffix(".pdf"), bbox_inches="tight", pad_inches=0.06, facecolor="white"
            )
        plt.close(fig)


if __name__ == "__main__":
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", type=Path, default=root / "outputs/cad_demo/trajectory.csv")
    parser.add_argument("--output", type=Path, default=root / "outputs/cad_demo/contact_forces.png")
    parser.add_argument("--pdf", action="store_true", help="Also export a vector PDF")
    args = parser.parse_args()
    plot_cad_forces(args.csv, args.output, export_pdf=args.pdf)
