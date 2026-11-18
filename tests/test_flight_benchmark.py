"""Tests for the decoupled free-flight quadrotor controller and benchmark suite."""

from __future__ import annotations

import numpy as np
import pandas as pd
import pytest

from towercatch.flight import lemniscate_3d, render_flight_scenes, run_drone_benchmarks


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
    table, saved = run_drone_benchmarks(tmp_path, dt=0.002, payload="with-booster", make_plot=True)
    assert isinstance(table, pd.DataFrame) and len(table) == 7
    by_id = table.set_index("id")

    assert by_id["with_booster"].all()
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

    traj = pd.read_csv(tmp_path / "Case_3_Nominal_DragFlatSE3" / "trajectory.csv")
    pose_cols = ("rocket_x", "rocket_y", "rocket_z", "rocket_qw", "rocket_qx", "rocket_qy", "rocket_qz")
    assert all(col in traj.columns for col in pose_cols)

    scenes = render_flight_scenes(tmp_path, glb=None)
    assert len(scenes) == 2
    for scene_name in ("lemniscate_sequence.png", "disturbed_scene.png"):
        scene_path = tmp_path / scene_name
        assert scene_path.exists() and scene_path.stat().st_size > 0


def test_bare_drone_and_payload_comparison_suite(tmp_path):
    pytest.importorskip("mujoco")
    table, saved = run_drone_benchmarks(tmp_path, dt=0.002, payload="both", make_plot=True)
    assert len(table) == 14
    assert not table["saturated"].any()

    bare = table[~table["with_booster"]].set_index("id")
    booster = table[table["with_booster"]].set_index("id")
    assert len(bare) == 7 and len(booster) == 7
    assert (bare["actual_mass_kg"] <= 4.61).all()
    assert (booster["actual_mass_kg"] >= 15.99).all()

    # Bare drone nominal ablation with scaled inertia gains
    assert (
        float(bare.loc["Case_3_Nominal_DragFlatSE3", "pos_rmse_mm"])
        < 2.0
        < float(bare.loc["Case_2_Nominal_FlatSE3", "pos_rmse_mm"])
        < float(bare.loc["Case_1_Nominal_QuasiStatic", "pos_rmse_mm"])
    )
    assert (
        float(bare.loc["Case_3_Nominal_DragFlatSE3", "max_att_error_deg"])
        < 0.05
        < float(bare.loc["Case_2_Nominal_FlatSE3", "max_att_error_deg"])
        < float(bare.loc["Case_1_Nominal_QuasiStatic", "max_att_error_deg"])
    )

    # Bare drone disturbed robustness (crosswind + +15% bare mass = -5.89 N)
    rmse_bare_nom = float(bare.loc["Case_5_Disturbed_DragFlatSE3", "pos_rmse_mm"])
    rmse_bare_adapt = float(bare.loc["Case_6_Disturbed_AdaptiveSE3", "pos_rmse_mm"])
    rmse_bare_dob = float(bare.loc["Case_7_Disturbed_DOB_SE3", "pos_rmse_mm"])
    assert rmse_bare_dob < 40.0 < rmse_bare_adapt < rmse_bare_nom
    assert float(bare.loc["Case_7_Disturbed_DOB_SE3", "final_est_df_z_N"]) == pytest.approx(
        -0.6 * 9.81, abs=1.2
    )

    # Cross-payload physical comparison: bare drone uses < 22 N/rotor vs booster < 65 N
    assert float(bare["peak_rotor_thrust_N"].max()) < 22.0
    assert float(booster["peak_rotor_thrust_N"].max()) < 65.0
    assert float(bare["peak_rotor_thrust_N"].max()) < float(booster["peak_rotor_thrust_N"].min())

    assert len(saved) == 10
    for rel in (
        "summary.md",
        "summary.csv",
        "payload_comparison.png",
        "payload_comparison.pdf",
        "bare_drone/nominal_ablation.png",
        "with_booster/nominal_ablation.png",
    ):
        p = tmp_path / rel
        assert p.exists() and p.stat().st_size > 0

    scenes = render_flight_scenes(tmp_path, glb=None)
    assert len(scenes) == 5
    for rel in (
        "bare_drone/lemniscate_sequence.png",
        "bare_drone/disturbed_scene.png",
        "with_booster/lemniscate_sequence.png",
        "with_booster/disturbed_scene.png",
        "payload_scene_comparison.png",
    ):
        p = tmp_path / rel
        assert p.exists() and p.stat().st_size > 0
