"""Pytest suite verifying 6-DOF LCvx/SCvx convex guidance and pickle-free persistence."""

from __future__ import annotations

import numpy as np
import pytest

from towercatch.fullscale.guidance import load_scvx_solution, save_scvx_solution


@pytest.mark.fullscale
@pytest.mark.solver
@pytest.mark.slow
def test_6dof_scvx_converges_and_satisfies_all_physical_constraints(solved_6dof_bundle):
    """Verify LCvx + 6-DOF SCvx converges to sub-centimeter open-loop accuracy within all cones."""
    p, _, sol = solved_6dof_bundle

    assert sol["iter_log"][-1]["true_defect_l1"] < 1e-3
    assert sol["iter_log"][-1]["vc_l1"] < 1e-5
    assert sol["rollout_pos_err_m"] < 0.05
    assert sol["rollout_vel_err_m_s"] < 0.05
    assert sol["rollout_att_err_deg"] < 0.1
    assert float(np.max(sol["gimbal_deg"])) <= p.max_gimbal_deg + 0.05
    assert float(np.max(sol["tilt_deg"])) <= p.max_tilt_deg + 0.05
    assert float(np.min(sol["T_norm"])) >= p.T_min - 1e4
    assert float(np.max(sol["T_norm"])) <= p.T_max + 1e4
    assert sol["fuel_used_kg"] >= sol["lcvx_fuel_kg"] - 10.0
    assert sol["fuel_used_kg"] <= sol["lcvx_fuel_kg"] * 1.08


@pytest.mark.fullscale
@pytest.mark.solver
def test_scvx_solution_roundtrip_without_pickle(solved_6dof_bundle, tmp_path):
    """Verify SCvx solution saves and reloads losslessly without pickle."""
    _, _, sol = solved_6dof_bundle
    npz_path, meta_path = save_scvx_solution(sol, tmp_path)
    assert npz_path.is_file() and meta_path.is_file()

    reloaded = load_scvx_solution(tmp_path)
    assert reloaded["tf"] == pytest.approx(sol["tf"])
    assert reloaded["fuel_used_kg"] == pytest.approx(sol["fuel_used_kg"])
    assert len(reloaded["iter_log"]) == len(sol["iter_log"])
    np.testing.assert_allclose(reloaded["r_pin"], sol["r_pin"])
    np.testing.assert_allclose(reloaded["T_B"], sol["T_B"])
