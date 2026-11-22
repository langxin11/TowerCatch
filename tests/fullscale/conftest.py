"""Shared pytest fixtures for full-scale 6-DOF Mechazilla tests."""

from __future__ import annotations

import pytest


@pytest.fixture(scope="session")
def solved_6dof_bundle():
    pytest.importorskip("cvxpy")
    pytest.importorskip("clarabel")

    from towercatch.fullscale.guidance import (
        BoundaryConditions6DOF,
        Rocket6DOFParams,
        solve_6dof_scvx,
    )

    p = Rocket6DOFParams()
    bc = BoundaryConditions6DOF()
    sol = solve_6dof_scvx(p, bc, max_iters=8)
    return p, bc, sol


@pytest.fixture(scope="session")
def fullscale_catch_run(solved_6dof_bundle, tmp_path_factory):
    pytest.importorskip("mujoco")

    from towercatch.fullscale.catch import (
        MuJoCoCatchConfig,
        run_mujoco_6dof_catch,
        save_catch_trajectory,
    )
    from towercatch.fullscale.guidance import save_scvx_solution
    import json
    import numpy as np

    p, bc, sol = solved_6dof_bundle
    run_dir = tmp_path_factory.mktemp("fullscale_6dof_run")
    mj = run_mujoco_6dof_catch(
        p,
        bc,
        scvx_sol=sol,
        cfg=MuJoCoCatchConfig(render_frames=False),
    )
    save_scvx_solution(sol, run_dir)
    save_catch_trajectory(mj["history"], run_dir)
    summary = {
        "params": p.to_dict(),
        "scvx_6dof": {
            "tf_optimal_s": sol["tf"],
            "lcvx_3dof_fuel_kg": sol["lcvx_fuel_kg"],
            "scvx_6dof_fuel_kg": sol["fuel_used_kg"],
            "iterations": len(sol["iter_log"]),
            "final_defect_l1": sol["iter_log"][-1]["true_defect_l1"],
            "final_vc_l1": sol["iter_log"][-1]["vc_l1"],
            "max_gimbal_deg": float(np.max(sol["gimbal_deg"])),
            "max_tilt_deg": float(np.max(sol["tilt_deg"])),
            "rollout_pos_err_m": sol["rollout_pos_err_m"],
            "rollout_vel_err_m_s": sol["rollout_vel_err_m_s"],
            "rollout_att_err_deg": sol["rollout_att_err_deg"],
        },
        "mujoco_6dof_catch": {k: v for k, v in mj.items() if k != "history"},
    }
    (run_dir / "mujoco_6dof_summary.json").write_text(
        json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    return p, bc, sol, mj, run_dir
