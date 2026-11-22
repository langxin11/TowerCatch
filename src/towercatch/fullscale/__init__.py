"""Full-scale SpaceX Mechazilla 6-DOF convex guidance and MuJoCo 4.0 contact simulation.

This subpackage stays lightweight on import: optional convex solvers (``cvxpy`` /
``clarabel``) and media encoders (``imageio``) are imported lazily only when invoked.
"""

from __future__ import annotations

from typing import Any

__all__ = [
    "BoundaryConditions6DOF",
    "MuJoCoCatchConfig",
    "Rocket6DOFParams",
    "build_all_visual_assets",
    "load_scvx_solution",
    "plot_cn_thesis_catch_phases",
    "plot_from_run_dir",
    "plot_ieee_6dof_overview",
    "render_run_artifacts",
    "resolved_scene_xml",
    "run_fullscale_6dof_pipeline",
    "run_mujoco_6dof_catch",
    "sample_reference",
    "save_scvx_solution",
    "solve_6dof_scvx",
    "solve_lcvx_fixed_tf",
    "solve_lcvx_free_tf",
]

_LAZY_EXPORTS: dict[str, tuple[str, str]] = {
    "BoundaryConditions6DOF": (".guidance", "BoundaryConditions6DOF"),
    "Rocket6DOFParams": (".guidance", "Rocket6DOFParams"),
    "load_scvx_solution": (".guidance", "load_scvx_solution"),
    "sample_reference": (".guidance", "sample_reference"),
    "save_scvx_solution": (".guidance", "save_scvx_solution"),
    "solve_6dof_scvx": (".guidance", "solve_6dof_scvx"),
    "solve_lcvx_fixed_tf": (".guidance", "solve_lcvx_fixed_tf"),
    "solve_lcvx_free_tf": (".guidance", "solve_lcvx_free_tf"),
    "MuJoCoCatchConfig": (".catch", "MuJoCoCatchConfig"),
    "run_mujoco_6dof_catch": (".catch", "run_mujoco_6dof_catch"),
    "plot_cn_thesis_catch_phases": (".plot", "plot_cn_thesis_catch_phases"),
    "plot_from_run_dir": (".plot", "plot_from_run_dir"),
    "plot_ieee_6dof_overview": (".plot", "plot_ieee_6dof_overview"),
    "render_run_artifacts": (".render", "render_run_artifacts"),
    "resolved_scene_xml": (".resources", "resolved_scene_xml"),
    "run_fullscale_6dof_pipeline": (".pipeline", "run_fullscale_6dof_pipeline"),
    "build_all_visual_assets": (".visual_assets", "build_all_visual_assets"),
}


def __getattr__(name: str) -> Any:
    if name in _LAZY_EXPORTS:
        module_name, attr_name = _LAZY_EXPORTS[name]
        from importlib import import_module

        module = import_module(module_name, __name__)
        return getattr(module, attr_name)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
