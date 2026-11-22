"""Tests for full-scale IEEE & Chinese Thesis plotting including forced _maniplot fallback."""

from __future__ import annotations

import pytest

from towercatch._maniplot import get_fallback_maniplot
from towercatch.fullscale.plot import plot_from_run_dir


@pytest.mark.fullscale
@pytest.mark.solver
def test_plot_from_run_dir_exports_ieee_and_cn_thesis(fullscale_catch_run, tmp_path):
    _, _, _, _, run_dir = fullscale_catch_run
    out_dir = tmp_path / "plots_default"
    saved = plot_from_run_dir(run_dir, out_dir, preset="both")
    names = {p.name for p in saved}
    assert {
        "fig1_ieee_6dof_overview.pdf",
        "fig1_ieee_6dof_overview.png",
        "fig2_cn_thesis_catch_phases.pdf",
        "fig2_cn_thesis_catch_phases.png",
    }.issubset(names)
    for path in saved:
        assert path.is_file() and path.stat().st_size > 1024


@pytest.mark.fullscale
@pytest.mark.solver
def test_plot_from_run_dir_works_under_forced_maniplot_fallback(fullscale_catch_run, tmp_path):
    """Ensure built-in fallback covers get_figsize and plot_3d_trajectory without external maniplot."""
    _, _, _, _, run_dir = fullscale_catch_run
    out_dir = tmp_path / "plots_fallback"
    fallback = get_fallback_maniplot()
    assert hasattr(fallback, "get_figsize")
    assert hasattr(fallback, "plot_3d_trajectory")

    saved = plot_from_run_dir(run_dir, out_dir, preset="both", mplt=fallback)
    assert len(saved) == 4
    for path in saved:
        assert path.is_file() and path.stat().st_size > 1024
