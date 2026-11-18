"""TowerCatch 四大基准场景对照评测脚本。

评测工况对照（详见 docs/legacy_shell_clamp/workflow_and_control.md 与
docs/legacy_shell_clamp/validation_plan.md）：
Case A: 位置闭合基线 (Position Control)
Case B: 位置闭合 + 被动缓冲 (Position + Soft Solref)
Case C: 主动导纳控制 (Admittance Control)
Case D: 主动导纳 + 侧向偏差 (Admittance with 20mm lateral offset)

运行方式：
    uv run python scripts/run_benchmarks.py
"""

from __future__ import annotations

from pathlib import Path
import sys

from towercatch.config import load_config
from towercatch.sim import run


BENCHMARKS = [
    {
        "id": "Case_A_Position",
        "desc": "位置闭合基线 (无导纳调适)",
        "overrides": ["controller.type=position", "scenario.label=bench_case_a_pos"],
    },
    {
        "id": "Case_B_Pos_Passive",
        "desc": "位置闭合 + 软接触垫缓冲 (solref=[0.02, 1])",
        "overrides": [
            "controller.type=position",
            "contact.solref=[0.02, 1.0]",
            "scenario.label=bench_case_b_pos_soft",
        ],
    },
    {
        "id": "Case_C_Admittance",
        "desc": "主动导纳柔顺夹持 (对称基准)",
        "overrides": ["controller.type=admittance", "scenario.label=bench_case_c_admit"],
    },
    {
        "id": "Case_D_Admit_Offset",
        "desc": "主动导纳 + 20mm 侧向偏差冲击",
        "overrides": [
            "controller.type=admittance",
            "scenario.rocket_offset_m=[0.0, 0.02, 0.0]",
            "scenario.label=bench_case_d_offset",
        ],
    },
]


def to_markdown_table(rows: list[dict]) -> str:
    if not rows:
        return ""
    headers = list(rows[0].keys())
    lines = [
        "| " + " | ".join(headers) + " |",
        "| " + " | ".join(["---"] * len(headers)) + " |",
    ]
    for r in rows:
        lines.append("| " + " | ".join(str(r.get(h, "")) for h in headers) + " |")
    return "\n".join(lines)


def main() -> int:
    print("=" * 70)
    print("TowerCatch 基准场景对比评测 (Benchmarks Suite)")
    print("=" * 70)

    results = []
    out_dir = Path("outputs/benchmarks")
    out_dir.mkdir(parents=True, exist_ok=True)

    for case in BENCHMARKS:
        cid = case["id"]
        desc = case["desc"]
        print(f"\n>> 正在执行: {cid} ({desc})...")
        cfg = load_config("configs/baseline.yaml", case["overrides"])
        res = run(cfg, plant_kind="mujoco", out_root=out_dir, make_plot=True)
        s = res.summary

        tc_l = s.get("first_contact_left_s")
        tc_r = s.get("first_contact_right_s")
        dt_c = s.get("contact_time_diff_s")
        results.append({
            "工况名称": cid,
            "说明": desc,
            "左臂首触 [s]": round(tc_l, 3) if tc_l is not None else "-",
            "右臂首触 [s]": round(tc_r, 3) if tc_r is not None else "-",
            "触差 [ms]": round(dt_c * 1000, 1) if dt_c is not None else "-",
            "峰值力 [N]": f"{s.get('peak_touch_left_N', 0):.1f}/{s.get('peak_touch_right_N', 0):.1f}",
            "力上升率 [N/s]": round(s.get("peak_force_rise_rate_Nps", 0), 1),
            "力差RMS [N]": round(s.get("force_diff_rms_N", 0), 2),
            "峰值力矩 [N·m]": round(s.get("motor_peak_torque_Nm", 0), 1),
            "力矩饱和比 [%]": round(s.get("torque_saturation_fraction", 0) * 100, 1),
            "终态保持": "[OK] 是" if s.get("held_at_end") else "[FAIL] 否",
        })

    md_table = to_markdown_table(results)
    print("\n" + "=" * 70)
    print("评测结果对比汇总表：")
    print("=" * 70)
    print(md_table)

    md_path = out_dir / "summary.md"
    with open(md_path, "w", encoding="utf-8") as f:
        f.write("# TowerCatch 四大基准场景评测对比\n\n")
        f.write(md_table)
        f.write("\n\n*注：由 scripts/run_benchmarks.py 自动生成*\n")

    print(f"\n对比报告已保存至: {md_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
