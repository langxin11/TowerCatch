"""Tests for the decoupled free-flight quadrotor controller and benchmark suite."""

from __future__ import annotations

import numpy as np
import pandas as pd
import pytest

from towercatch.flight import lemniscate_3d, run_drone_benchmarks


def test_lemniscate_3d_boundary_and_derivatives():
    center = np.array([0.5, -0.2, 2.5])
    p0, v0, a0, j0, _ = lemniscate_3d(0.0, duration=15.0, center=center)
    pe, ve, ae, je, _ = lemniscate_3d(15.0, duration=15.0, center=center)
    np.testing.assert_allclose(p0, center, atol=1e-12)
    np.testing.assert_allclose(pe, center, atol=1e-12)
    np.testing.assert_allclose(v0, np.zeros(3), atol=1e-12)
    np.testing.assert_allclose(a0, np.zeros(3), atol=1e-12)
    np.testing.assert_allclose(j0, np.zeros(3), atol=1e-12)
    np.testing.assert_allclose(ve, np.zeros(3), atol=1e-12)
    np.testing.assert_allclose(ae, np.zeros(3), atol=1e-12)
    np.testing.assert_allclose(je, np.zeros(3), atol=1e-12)

    eps = 1e-5
    t_eval = 4.2
    _, vel, acc, jerk, snap = lemniscate_3d(t_eval, duration=15.0, center=center)
    pp, vp, ap, jp, _ = lemniscate_3d(t_eval + eps, duration=15.0, center=center)
    pm, vm, am, jm, _ = lemniscate_3d(t_eval - eps, duration=15.0, center=center)
    np.testing.assert_allclose(vel, (pp - pm) / (2.0 * eps), atol=1e-8)
    np.testing.assert_allclose(acc, (vp - vm) / (2.0 * eps), atol=1e-8)
    np.testing.assert_allclose(jerk, (ap - am) / (2.0 * eps), atol=1e-7)
    np.testing.assert_allclose(snap, (jp - jm) / (2.0 * eps), atol=1e-6)


def test_drone_benchmark_suite_ablation_and_outputs(tmp_path):
    pytest.importorskip("mujoco")
    table, saved = run_drone_benchmarks(tmp_path, dt=0.002, make_plot=True)
    assert isinstance(table, pd.DataFrame) and len(table) == 7
    by_id = table.set_index("id")

    assert not by_id["saturated"].any()
    assert (by_id["peak_rotor_thrust_N"] < 65.0).all()

    # 1. Nominal Lemniscate ablation
    rmse_quasi = float(by_id.loc["Case_1_Nominal_QuasiStatic", "pos_rmse_mm"])
    rmse_flat = float(by_id.loc["Case_2_Nominal_FlatSE3", "pos_rmse_mm"])
    rmse_drag = float(by_id.loc["Case_3_Nominal_DragFlatSE3", "pos_rmse_mm"])
    assert rmse_drag < 2.0 < rmse_flat < rmse_quasi

    att_quasi = float(by_id.loc["Case_1_Nominal_QuasiStatic", "max_att_error_deg"])
    att_flat = float(by_id.loc["Case_2_Nominal_FlatSE3", "max_att_error_deg"])
    att_drag = float(by_id.loc["Case_3_Nominal_DragFlatSE3", "max_att_error_deg"])
    assert att_drag < 0.05 < att_flat < att_quasi

    assert float(by_id.loc["Case_4_Nominal_ApproachHover", "pos_rmse_mm"]) < 1.0
    assert float(by_id.loc["Case_4_Nominal_ApproachHover", "terminal_pos_error_mm"]) < 0.5

    # 2. Disturbed robustness comparison (wind + +15% booster mass mismatch)
    rmse_nom_d = float(by_id.loc["Case_5_Disturbed_DragFlatSE3", "pos_rmse_mm"])
    rmse_adapt = float(by_id.loc["Case_6_Disturbed_AdaptiveSE3", "pos_rmse_mm"])
    rmse_dob = float(by_id.loc["Case_7_Disturbed_DOB_SE3", "pos_rmse_mm"])
    assert rmse_dob < 15.0 < rmse_adapt < 55.0 < rmse_nom_d

    term_nom_d = float(by_id.loc["Case_5_Disturbed_DragFlatSE3", "terminal_pos_error_mm"])
    term_adapt = float(by_id.loc["Case_6_Disturbed_AdaptiveSE3", "terminal_pos_error_mm"])
    term_dob = float(by_id.loc["Case_7_Disturbed_DOB_SE3", "terminal_pos_error_mm"])
    assert term_dob < 12.0 < term_adapt < 40.0 < term_nom_d

    dob_est_z = float(by_id.loc["Case_7_Disturbed_DOB_SE3", "final_est_df_z_N"])
    assert dob_est_z == pytest.approx(-1.8 * 9.81, abs=1.5)

    expected_files = (
        "summary.csv",
        "summary.json",
        "summary.md",
        "nominal_ablation.png",
        "nominal_ablation.pdf",
        "disturbed_robustness.png",
        "disturbed_robustness.pdf",
    )
    for name in expected_files:
        path = tmp_path / name
        assert path.exists() and path.stat().st_size > 0
    assert len(saved) == 4
