"""命令行入口：  uv run towercatch <preflight|run|sweep|plot> ...

preflight  仿真前检查（不需要 MuJoCo）
run        运行一次仿真并写出产物
sweep      对单个参数逐值扫描并汇总指标
plot       从已有运行目录重画图
所有子命令支持 --config 与重复的 --set key=value（点号路径，如 controller.type=position）。
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import pandas as pd
import yaml

from .config import ConfigError, load_config, parse_override
from .preflight import format_report, has_failures, run_preflight


def _add_common(p: argparse.ArgumentParser) -> None:
    p.add_argument("--config", default=None, help="配置文件，默认 configs/baseline.yaml")
    p.add_argument("--set", dest="overrides", action="append", default=[], metavar="KEY=VALUE",
                   help="覆盖配置项，可重复，例如 --set controller.type=position")


def _add_run_opts(p: argparse.ArgumentParser) -> None:
    p.add_argument("--plant", choices=["mujoco", "toy"], default="mujoco",
                   help="toy 只用于检查流水线，不是物理仿真")
    p.add_argument("--out", default=None, help="输出根目录，默认 outputs/")
    p.add_argument("--no-plot", action="store_true")
    p.add_argument("--skip-preflight", action="store_true", help="跳过运行前的 preflight")


def _preflight_gate(cfg, skip: bool) -> bool:
    if skip:
        return True
    checks = run_preflight(cfg)
    bad = [c for c in checks if c.status in ("FAIL", "WARN")]
    if has_failures(checks):
        print(format_report(checks), file=sys.stderr)
        print("\npreflight 有 FAIL，已中止。修复后重试，或用 --skip-preflight 强制运行。",
              file=sys.stderr)
        return False
    for c in bad:
        print(f"[{c.status}] {c.name}: {c.detail}", file=sys.stderr)
    return True


def _cmd_preflight(args) -> int:
    cfg = load_config(args.config, args.overrides)
    checks = run_preflight(cfg)
    print(format_report(checks))
    return 1 if has_failures(checks) else 0


def _print_summary(res) -> None:
    s = res.summary
    keys = ["first_contact_left_s", "first_contact_right_s", "contact_time_diff_s",
            "peak_touch_left_N", "peak_touch_right_N", "peak_force_rise_rate_Nps",
            "force_diff_rms_N", "slip_max_m", "slip_final_m", "friction_utilization_max",
            "motor_peak_torque_Nm", "ground_contact", "force_trip", "held_at_end"]
    print(f"输出目录: {res.out_dir}")
    for k in keys:
        v = s.get(k)
        print(f"  {k:28s} {v if not isinstance(v, float) else round(v, 5)}")


def _cmd_run(args) -> int:
    from .sim import run

    cfg = load_config(args.config, args.overrides)
    if not _preflight_gate(cfg, args.skip_preflight):
        return 2
    res = run(cfg, args.plant, out_root=args.out, make_plot=not args.no_plot,
              overrides=args.overrides)
    _print_summary(res)
    return 0


def _cmd_sweep(args) -> int:
    from .sim import sweep

    cfg = load_config(args.config, args.overrides)
    if not _preflight_gate(cfg, args.skip_preflight):
        return 2
    values = [yaml.safe_load(v) for v in args.values]
    parse_override(f"{args.param}=0")  # 仅校验键名格式
    sweep_dir, table = sweep(args.config, args.overrides, args.param, values, args.plant,
                             args.out, make_plot=not args.no_plot)
    with pd.option_context("display.width", 200, "display.max_columns", 20):
        print(table.to_string(index=False))
    print(f"\n汇总: {sweep_dir / 'sweep_summary.csv'}")
    return 0


def _cmd_plot(args) -> int:
    from .plot import plot_run

    run_dir = Path(args.run_dir)
    df = pd.read_csv(run_dir / "timeseries.csv")
    summary = json.loads((run_dir / "summary.json").read_text(encoding="utf-8"))
    out = plot_run(df, summary["meta"], run_dir / "plot.png")
    print(f"已写出 {out}")
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="towercatch", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("preflight", help="仿真前检查（几何、摩擦承载、参数一致性）")
    _add_common(p)
    p.set_defaults(func=_cmd_preflight)

    p = sub.add_parser("run", help="运行一次仿真")
    _add_common(p)
    _add_run_opts(p)
    p.set_defaults(func=_cmd_run)

    p = sub.add_parser("sweep", help="对单个参数逐值扫描")
    _add_common(p)
    _add_run_opts(p)
    p.add_argument("--param", required=True, help="点号路径，如 contact.mu")
    p.add_argument("--values", nargs="+", required=True, help="取值，按 YAML 解析，如 0.3 0.5 0.8")
    p.set_defaults(func=_cmd_sweep)

    p = sub.add_parser("plot", help="从运行目录重画图")
    p.add_argument("run_dir")
    p.set_defaults(func=_cmd_plot)

    args = parser.parse_args(argv)
    try:
        return args.func(args)
    except ConfigError as exc:
        print(f"配置错误: {exc}", file=sys.stderr)
        return 2
    except ModuleNotFoundError as exc:
        if exc.name == "mujoco":
            print("未安装 mujoco：请先 `uv sync`；或加 --plant toy 仅检查流水线。", file=sys.stderr)
            return 2
        raise
