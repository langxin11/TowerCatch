"""End-to-end orchestration and artifact persistence for full-scale 6-DOF Mechazilla runs."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Dict, Optional

import numpy as np

from .catch import MuJoCoCatchConfig, run_mujoco_6dof_catch, save_catch_trajectory
from .guidance import BoundaryConditions6DOF, Rocket6DOFParams, save_scvx_solution, solve_6dof_scvx


def run_fullscale_6dof_pipeline(
    output_dir: Path,
    *,
    params: Optional[Rocket6DOFParams] = None,
    bc: Optional[BoundaryConditions6DOF] = None,
    cfg: Optional[MuJoCoCatchConfig] = None,
    scvx_nodes: int = 28,
    max_iters: int = 8,
    make_plots: bool = False,
    plot_preset: str = "both",
    render: bool = False,
    require_render: bool = False,
) -> Dict[str, Any]:
    """Run LCvx + 6-DOF SCvx + MuJoCo 4.0 contact catch and persist pickle-free run artifacts."""
    out = Path(output_dir).resolve()
    out.mkdir(parents=True, exist_ok=True)

    p = params if params is not None else Rocket6DOFParams()
    bc_eff = bc if bc is not None else BoundaryConditions6DOF()
    cfg_eff = cfg if cfg is not None else MuJoCoCatchConfig()
    if render or require_render:
        cfg_eff.render_frames = True
        cfg_eff.require_render = bool(require_render)

    scvx = solve_6dof_scvx(p, bc_eff, N=scvx_nodes, max_iters=max_iters)
    mj = run_mujoco_6dof_catch(
        p,
        bc_eff,
        scvx_sol=scvx,
        cfg=cfg_eff,
        output_dir=out if cfg_eff.render_frames else None,
    )

    save_scvx_solution(scvx, out)
    save_catch_trajectory(mj["history"], out)

    plot_files: list[str] = []
    if make_plots:
        from .plot import plot_from_run_dir

        saved = plot_from_run_dir(out, out, preset=plot_preset)
        plot_files = [str(pth) for pth in saved]

    summary: Dict[str, Any] = {
        "schema_version": "1.0",
        "params": p.to_dict(),
        "boundary_conditions": bc_eff.to_dict(),
        "catch_config": cfg_eff.to_dict(),
        "solver": {
            "scvx_nodes": int(scvx_nodes),
            "max_iters": int(max_iters),
        },
        "scvx_6dof": {
            "tf_optimal_s": scvx["tf"],
            "lcvx_3dof_fuel_kg": scvx["lcvx_fuel_kg"],
            "scvx_6dof_fuel_kg": scvx["fuel_used_kg"],
            "iterations": len(scvx["iter_log"]),
            "final_defect_l1": scvx["iter_log"][-1]["true_defect_l1"],
            "final_vc_l1": scvx["iter_log"][-1]["vc_l1"],
            "max_gimbal_deg": float(np.max(scvx["gimbal_deg"])),
            "max_tilt_deg": float(np.max(scvx["tilt_deg"])),
            "rollout_pos_err_m": scvx["rollout_pos_err_m"],
            "rollout_vel_err_m_s": scvx["rollout_vel_err_m_s"],
            "rollout_att_err_deg": scvx["rollout_att_err_deg"],
            "total_solve_time_s": scvx["total_solve_time_s"],
        },
        "mujoco_6dof_catch": {k: v for k, v in mj.items() if k != "history"},
        "artifacts": {
            "scvx_solution_npz": str(out / "scvx_solution.npz"),
            "scvx_meta_json": str(out / "scvx_meta.json"),
            "catch_trajectory_npz": str(out / "catch_trajectory.npz"),
            "plot_files": plot_files,
        },
    }
    (out / "mujoco_6dof_summary.json").write_text(
        json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    return summary
