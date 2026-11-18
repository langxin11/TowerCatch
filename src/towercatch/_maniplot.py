"""Bridge to the local ``maniplot`` publication plotting package with fallback support."""

from __future__ import annotations

from functools import lru_cache
from pathlib import Path
import sys
from types import SimpleNamespace
from typing import Iterable, Sequence

from .config import project_root

VALID_PRESETS = ("cn_thesis", "ieee", "corl")
DEFAULT_PRESET = "cn_thesis"

_PRESET_LAYOUTS = {
    "cn_thesis": "thesis_full",
    "ieee": "ieee_double",
    "corl": "corl_double",
}

_FALLBACK_WIDTHS = {
    "ieee_single": 3.50,
    "ieee_double": 7.16,
    "corl_single": 3.25,
    "corl_double": 6.75,
    "thesis_full": 5.80,
    "thesis_half": 2.85,
}

_FALLBACK_XYZ_COLORS = {"x": "#D55E00", "y": "#009E73", "z": "#005596"}
_FALLBACK_SEMANTIC_COLORS = {
    "ours": "#C0392B",
    "ours_alt": "#005596",
    "reference": "#111827",
    "limit": "#DC2626",
    "baseline_muted": "#64748B",
}
_FALLBACK_PHASE_COLORS = ["#E0F2FE", "#FEF3C7", "#FCE7F3", "#DCFCE7", "#F3E8FF"]


def _build_fallback():
    import matplotlib as mpl
    import matplotlib.pyplot as plt

    def use_style(preset: str = "cn_thesis", **_kwargs) -> None:
        key = preset.lower().strip()
        if key not in VALID_PRESETS:
            raise ValueError(f"Unknown preset '{preset}'. Choose from: {VALID_PRESETS}")
        mpl.rcdefaults()
        is_cn = key == "cn_thesis"
        is_corl = key == "corl"
        mpl.rcParams.update(
            {
                "figure.facecolor": "white",
                "axes.facecolor": "white",
                "savefig.facecolor": "white",
                "savefig.dpi": 600,
                "savefig.bbox": "tight",
                "savefig.pad_inches": 0.04,
                "pdf.fonttype": 42,
                "ps.fonttype": 42,
                "svg.fonttype": "none",
                "axes.unicode_minus": False,
                "font.family": "sans-serif" if is_corl else "serif",
                "font.serif": ["SimSun", "Times New Roman", "DejaVu Serif"],
                "font.sans-serif": ["Arial", "Microsoft YaHei", "DejaVu Sans"],
                "mathtext.fontset": "dejavusans" if is_corl else "stix",
                "font.size": 10.0 if is_cn else 8.5,
                "axes.titlesize": 10.5 if is_cn else 9.0,
                "axes.titleweight": "normal" if is_cn else "bold",
                "axes.labelsize": 10.0 if is_cn else 8.5,
                "xtick.labelsize": 9.0 if is_cn else 7.5,
                "ytick.labelsize": 9.0 if is_cn else 7.5,
                "legend.fontsize": 9.0 if is_cn else 7.5,
                "axes.spines.top": not is_corl,
                "axes.spines.right": not is_corl,
                "xtick.direction": "out" if is_corl else "in",
                "ytick.direction": "out" if is_corl else "in",
                "xtick.top": not is_corl,
                "ytick.right": not is_corl,
                "axes.grid": True,
                "axes.axisbelow": True,
                "grid.color": "#D0D5DD",
                "grid.linestyle": "--",
                "grid.linewidth": 0.55,
                "grid.alpha": 0.65,
                "legend.frameon": not is_corl,
                "legend.facecolor": "white",
                "legend.edgecolor": "#D0D5DD",
            }
        )

    def get_figsize(
        layout: str = "thesis_full",
        aspect: float = 0.62,
        nrows: int = 1,
        ncols: int = 1,
        height: float | None = None,
    ) -> tuple[float, float]:
        width = _FALLBACK_WIDTHS[layout]
        if height is not None:
            return (width, float(height))
        panel_h = (width / max(1, ncols)) * aspect * max(1, nrows)
        return (round(width, 2), round(max(1.65, min(panel_h, 9.0)), 2))

    def subplots(
        nrows: int = 1,
        ncols: int = 1,
        layout: str | None = None,
        aspect: float = 0.62,
        height: float | None = None,
        sharex: bool | str = False,
        sharey: bool | str = False,
        constrained_layout: bool = True,
        **kwargs,
    ):
        if "figsize" not in kwargs:
            chosen = layout or "thesis_full"
            kwargs["figsize"] = get_figsize(chosen, aspect, nrows, ncols, height)
        return plt.subplots(
            nrows=nrows,
            ncols=ncols,
            sharex=sharex,
            sharey=sharey,
            constrained_layout=constrained_layout,
            **kwargs,
        )

    def add_panel_labels(
        axes: Iterable,
        labels: Sequence[str] | None = None,
        loc: tuple[float, float] = (-0.14, 1.05),
        fontsize: float | None = None,
        fontweight: str = "bold",
    ) -> None:
        ax_list = list(axes.flat) if hasattr(axes, "flat") else list(axes)
        if labels is None:
            labels = [f"({chr(ord('a') + i)})" for i in range(len(ax_list))]
        size = fontsize or (float(mpl.rcParams["axes.titlesize"]) + 0.5)
        for ax, label in zip(ax_list, labels):
            ax.text(
                loc[0],
                loc[1],
                label,
                transform=ax.transAxes,
                fontsize=size,
                fontweight=fontweight,
                va="bottom",
                ha="right",
            )

    def add_task_phases(
        axes,
        phases: Sequence[tuple[float, float, str]],
        colors: Sequence[str] | None = None,
        alpha: float = 0.42,
        show_labels: bool = True,
        label_y: float = 0.94,
        divider_color: str = "#64748B",
    ) -> None:
        if hasattr(axes, "flat"):
            ax_list = list(axes.flat)
        elif isinstance(axes, (list, tuple)):
            ax_list = list(axes)
        else:
            ax_list = [axes]
        palette = list(colors) if colors is not None else _FALLBACK_PHASE_COLORS
        for idx, (t0, t1, name) in enumerate(phases):
            fill = palette[idx % len(palette)]
            for ax_i, ax in enumerate(ax_list):
                ax.axvspan(t0, t1, color=fill, alpha=alpha, zorder=0, lw=0)
                if idx > 0:
                    ax.axvline(t0, color=divider_color, linestyle=":", linewidth=0.75, alpha=0.75, zorder=1)
                if show_labels and ax_i == 0 and name:
                    trans = mpl.transforms.blended_transform_factory(ax.transData, ax.transAxes)
                    ax.text(
                        0.5 * (t0 + t1),
                        label_y,
                        name,
                        transform=trans,
                        ha="center",
                        va="top",
                        fontsize=float(mpl.rcParams["xtick.labelsize"]),
                        fontweight="bold",
                        color="#1E293B",
                        bbox=dict(boxstyle="round,pad=0.18", facecolor="white", edgecolor="none", alpha=0.78),
                        zorder=5,
                    )

    def savefig(fig, path: str | Path, formats: Sequence[str] = ("pdf", "png"), dpi: int = 600):
        base = Path(path)
        if base.suffix.lower() in (".png", ".pdf", ".svg", ".eps"):
            base = base.with_suffix("")
        base.parent.mkdir(parents=True, exist_ok=True)
        out = []
        for fmt in formats:
            ext = fmt.lstrip(".").lower()
            target = base.with_suffix(f".{ext}")
            fig.savefig(
                target,
                format=ext,
                dpi=dpi if ext in ("png", "jpg", "jpeg", "tif", "tiff") else None,
                bbox_inches="tight",
                pad_inches=0.06,
                facecolor="white",
                edgecolor="none",
            )
            out.append(target)
        return out

    return SimpleNamespace(
        XYZ_COLORS=_FALLBACK_XYZ_COLORS,
        SEMANTIC_COLORS=_FALLBACK_SEMANTIC_COLORS,
        PHASE_COLORS=_FALLBACK_PHASE_COLORS,
        use_style=use_style,
        subplots=subplots,
        add_panel_labels=add_panel_labels,
        add_task_phases=add_task_phases,
        savefig=savefig,
    )


@lru_cache(maxsize=1)
def get_maniplot():
    """Return the local ``maniplot`` module (with Agg backend) or a compatible fallback."""
    import matplotlib

    matplotlib.use("Agg")
    for candidate in (Path.home() / "maniplot", project_root().parent / "maniplot"):
        if (candidate / "maniplot" / "__init__.py").is_file():
            path_str = str(candidate)
            if path_str not in sys.path:
                sys.path.insert(0, path_str)
            import maniplot as mplt

            return mplt
    return _build_fallback()


def apply_preset(preset: str = DEFAULT_PRESET) -> str:
    """Activate a maniplot preset and return its recommended full-width layout name."""
    key = preset.lower().strip()
    if key not in VALID_PRESETS:
        raise ValueError(f"不支持的绘图预设 {preset!r}，可选: {', '.join(VALID_PRESETS)}")
    import matplotlib as mpl

    mplt = get_maniplot()
    mplt.use_style(key)
    if key == "cn_thesis":
        mpl.rcParams["axes.titleweight"] = "normal"
    return _PRESET_LAYOUTS[key]
