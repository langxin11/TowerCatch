"""仿真主循环与运行产物（时间序列 CSV、摘要 JSON、解析后的配置、图）。

每次运行写入 outputs/<时间戳>_<标签>_<控制器>_<plant>/，包含复现所需的全部信息：
config_resolved.yaml（含命令行覆盖后的完整参数）、timeseries.csv、summary.json（含版本与模型哈希）、plot.png。
"""

from __future__ import annotations

import hashlib
import json
import platform
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

import numpy as np
import pandas as pd
import yaml

from . import __version__
from .config import Config, load_config, project_root, resolve_path
from .controllers import make_controller
from .hoist import Hoist
from .metrics import Recorder, SummaryContext, summarize
from .mjcf_info import parse_mjcf
from .plant import Plant
from .plot import plot_run


@dataclass
class RunResult:
    out_dir: Path
    summary: dict
    frame: pd.DataFrame


def make_plant(kind: str, cfg: Config) -> Plant:
    if kind == "mujoco":
        from .mujoco_plant import MujocoPlant

        return MujocoPlant(cfg)
    if kind == "toy":
        from .toy import ToyPlant

        return ToyPlant(parse_mjcf(resolve_path(cfg.model.mjcf)), cfg)
    raise ValueError(f"未知 plant 类型 {kind!r}（可选 mujoco / toy）")


def run_episode(plant: Plant, cfg: Config) -> pd.DataFrame:
    """闭环运行 cfg.scenario.duration_s，返回时间序列。"""
    controller = make_controller(cfg.controller)
    hoist = Hoist(cfg.hoist, plant.weight_N)
    obs = plant.reset()
    controller.reset(obs)
    hoist.reset()
    rec = Recorder()
    n_steps = int(round(cfg.scenario.duration_s / plant.dt))
    for _ in range(n_steps):
        tension = hoist.tension(obs)
        out = controller.step(obs, plant.dt)
        rec.append(obs, out, tension)
        obs = plant.step(out.tau, tension)
    return rec.to_frame()


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()[:16]


def _meta(cfg: Config, plant: Plant, overrides: list[str]) -> dict:
    mjcf = resolve_path(cfg.model.mjcf)
    meta = {
        "towercatch_version": __version__,
        "timestamp": datetime.now().isoformat(timespec="seconds"),
        "python": platform.python_version(),
        "numpy": np.__version__,
        "plant": plant.kind,
        "mjcf": str(cfg.model.mjcf),
        "mjcf_sha256_16": _sha256(mjcf),
        "overrides": list(overrides),
        "label": cfg.scenario.label,
        "controller": cfg.controller.type,
        "kp": cfg.controller.kp_Nm_per_rad,
        "force_target_N": cfg.controller.force_target_N,
        "mu_eff": round(float(plant.mu_eff), 4),
        "transfer_fraction": cfg.hoist.transfer_fraction,
        "dt": plant.dt,
        "torque_limit_Nm": cfg.controller.torque_limit_Nm,
    }
    if plant.kind == "mujoco":
        import mujoco

        meta["mujoco"] = mujoco.__version__
    else:
        meta["warning"] = "toy plant: 仅用于流水线检查，不是物理仿真结果"
    return meta


def run(cfg: Config, plant_kind: str = "mujoco", out_root: str | Path | None = None,
        make_plot: bool = True, overrides: list[str] | None = None,
        out_name: str | None = None) -> RunResult:
    plant = make_plant(plant_kind, cfg)
    df = run_episode(plant, cfg)
    ctx = SummaryContext(
        weight_N=plant.weight_N, mu_eff=plant.mu_eff,
        torque_limit_Nm=cfg.controller.torque_limit_Nm,
        contact_threshold_N=cfg.controller.contact_threshold_N,
        slip_tolerance_m=cfg.scenario.slip_tolerance_m,
        creep_tolerance_mps=cfg.scenario.creep_tolerance_mps,
        transfer_fraction=cfg.hoist.transfer_fraction)
    summary = summarize(df, ctx)
    meta = _meta(cfg, plant, overrides or [])
    summary["meta"] = meta

    root = Path(out_root) if out_root else project_root() / "outputs"
    name = out_name or (f"{datetime.now():%Y%m%d-%H%M%S}_{cfg.scenario.label}_"
                        f"{cfg.controller.type}_{plant.kind}")
    out_dir = root / name
    out_dir.mkdir(parents=True, exist_ok=True)
    df.to_csv(out_dir / "timeseries.csv", index=False)
    (out_dir / "summary.json").write_text(
        json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
    with open(out_dir / "config_resolved.yaml", "w", encoding="utf-8") as f:
        yaml.safe_dump(cfg.to_dict(), f, allow_unicode=True, sort_keys=False)
    if make_plot:
        plot_run(df, meta, out_dir / "plot.png")
    return RunResult(out_dir, summary, df)


def sweep(config_path: str | Path | None, overrides: list[str], param: str, values: list,
          plant_kind: str = "mujoco", out_root: str | Path | None = None,
          make_plot: bool = False) -> tuple[Path, pd.DataFrame]:
    """对单个参数逐值运行，汇总关键指标到 sweep_summary.csv。"""
    root = Path(out_root) if out_root else project_root() / "outputs"
    sweep_dir = root / f"{datetime.now():%Y%m%d-%H%M%S}_sweep_{param.replace('.', '-')}_{plant_kind}"
    rows = []
    for v in values:
        ov = [*overrides, f"{param}={json.dumps(v)}"]
        cfg = load_config(config_path, ov)
        res = run(cfg, plant_kind, out_root=sweep_dir, make_plot=make_plot, overrides=ov,
                  out_name=f"{param.replace('.', '-')}={v}")
        s = res.summary
        rows.append({
            param: json.dumps(v), "peak_touch_total_N": s["peak_touch_total_N"],
            "peak_force_rise_rate_Nps": s["peak_force_rise_rate_Nps"],
            "force_diff_rms_N": s["force_diff_rms_N"], "slip_max_m": s["slip_max_m"],
            "slip_final_m": s["slip_final_m"], "motor_peak_torque_Nm": s["motor_peak_torque_Nm"],
            "friction_utilization_max": s["friction_utilization_max"],
            "ground_contact": s["ground_contact"], "force_trip": s["force_trip"],
            "held_at_end": s["held_at_end"], "run_dir": res.out_dir.name,
        })
    table = pd.DataFrame(rows)
    sweep_dir.mkdir(parents=True, exist_ok=True)
    table.to_csv(sweep_dir / "sweep_summary.csv", index=False)
    return sweep_dir, table
