"""端到端：配置 -> 仿真循环 -> 产物。用玩具被控对象，因此不需要 MuJoCo。

注意：这些测试验证的是控制/吊载/指标流水线的逻辑，不代表 MuJoCo 里的物理结论。
"""

import json

import pandas as pd
import pytest
import yaml

from towercatch.config import load_config
from towercatch.metrics import COLUMNS
from towercatch.sim import run, sweep


def _run(tmp_path, overrides=(), plot=False):
    cfg = load_config("configs/baseline.yaml", list(overrides))
    return run(cfg, "toy", out_root=tmp_path, make_plot=plot, overrides=list(overrides))


def test_run_writes_all_artifacts(tmp_path):
    res = _run(tmp_path, plot=True)
    for name in ("timeseries.csv", "summary.json", "config_resolved.yaml", "plot.png"):
        assert (res.out_dir / name).exists()
    df = pd.read_csv(res.out_dir / "timeseries.csv")
    assert list(df.columns) == COLUMNS and len(df) == 2000
    summary = json.loads((res.out_dir / "summary.json").read_text(encoding="utf-8"))
    meta = summary["meta"]
    assert meta["plant"] == "toy" and "warning" in meta and len(meta["mjcf_sha256_16"]) == 16
    resolved = yaml.safe_load((res.out_dir / "config_resolved.yaml").read_text(encoding="utf-8"))
    assert resolved["controller"]["type"] == "admittance"


def test_overrides_are_recorded_for_reproducibility(tmp_path):
    res = _run(tmp_path, ["controller.type=position", "contact.mu=0.6"])
    assert res.summary["meta"]["overrides"] == ["controller.type=position", "contact.mu=0.6"]
    assert res.summary["meta"]["mu_eff"] == pytest.approx(0.6)


def test_default_scenario_clamps_symmetrically(tmp_path):
    s = _run(tmp_path).summary
    assert s["contact_time_diff_s"] == pytest.approx(0.0, abs=0.01)
    assert s["held_at_end"] is True
    assert s["force_trip"] is False and s["ground_contact"] is False


def test_friction_load_transfer_boundary(tmp_path):
    """README 的 2*mu*N >= m*g：力不足 -> 下滑并触地；足够 -> 保持。"""
    weak = _run(tmp_path, ["hoist.transfer_fraction=1.0", "controller.force_target_N=70",
                           "scenario.duration_s=6.0"]).summary
    assert weak["held_at_end"] is False and weak["ground_contact"] is True
    assert weak["slip_max_m"] > 0.3
    strong = _run(tmp_path, ["hoist.transfer_fraction=1.0", "controller.force_target_N=110"]).summary
    assert strong["held_at_end"] is True and strong["slip_max_m"] < 0.005
    assert strong["load_transfer_actual"] == pytest.approx(1.0, abs=1e-3)


def test_slow_creep_is_not_mistaken_for_holding_in_a_short_run(tmp_path):
    """70 N 时承载上限 112 N 仅略低于重量 117.7 N：4 s 内尚未触地，但仍在蠕滑，不得判为保持。"""
    s = _run(tmp_path, ["hoist.transfer_fraction=1.0", "controller.force_target_N=70"]).summary
    assert s["ground_contact"] is False
    assert s["slip_speed_final_mps"] > 0.002
    assert s["held_at_end"] is False


def test_lateral_offset_makes_one_side_touch_first(tmp_path):
    s = _run(tmp_path, ["scenario.rocket_offset_m=[0,0.02,0]"]).summary
    assert s["first_contact_left_s"] < s["first_contact_right_s"]
    assert s["contact_time_diff_s"] > 0.05


def test_sweep_produces_one_row_per_value(tmp_path):
    out, table = sweep("configs/baseline.yaml", [], "controller.force_target_N", [30, 60, 90],
                       plant_kind="toy", out_root=tmp_path)
    assert len(table) == 3 and (out / "sweep_summary.csv").exists()
    peaks = table["peak_touch_total_N"].tolist()
    assert peaks == sorted(peaks)  # 目标力越大，峰值总力不减
