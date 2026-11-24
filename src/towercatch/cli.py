"""命令行入口：  uv run towercatch <preflight|run|sweep|plot|cad-sim|drone-sim|fullscale-6dof|...>

preflight              早期壳体夹持仿真前检查（不需要 MuJoCo）
run                    运行一次早期壳体夹持仿真并写出产物
sweep                  对早期夹持模型单个参数逐值扫描并汇总指标
plot                   从已有壳体夹持运行目录重画图
cad-sim                运行 CAD 吊绳支脚落轨接载仿真
drone-sim              运行四旋翼携一级火箭落轨接载仿真
drone-bench            运行无塔架四旋翼飞控消融与抗扰评测套件
cad-plot               绘制 CAD 支脚落轨受力对照图（双导出 PDF + PNG）
drone-plot             绘制四旋翼携箭追踪、推力与载荷转移图（双导出 PDF + PNG）
record-cad             录制 CAD 吊绳接载双视角演示视频
record-drone           录制四旋翼携箭接载双视角演示视频
record-flight          渲染无塔架飞控测评 3D 空间场景图与对比演示视频
fullscale-6dof         运行全尺寸 6-DOF 凸优化（LCvx+SCvx）与 MuJoCo 接触仿真
fullscale-plot         从已保存的全尺寸 6-DOF 运行目录导出 IEEE / 中文论文图
record-fullscale       从已保存的全尺寸 6-DOF 轨迹离线渲染分镜图与 GIF
build-fullscale-assets 生成全尺寸 PBR 贴图、STL 精模与 MJCF 到显式输出目录

早期壳体夹持命令支持 --config 与重复的 --set key=value。
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import pandas as pd
import yaml

from ._maniplot import DEFAULT_PRESET, VALID_PRESETS
from .config import ConfigError, load_config, parse_override, project_root
from .preflight import format_report, has_failures, run_preflight


def _add_common(p: argparse.ArgumentParser) -> None:
    p.add_argument("--config", default=None, help="配置文件，默认 configs/baseline.yaml")
    p.add_argument(
        "--set",
        dest="overrides",
        action="append",
        default=[],
        metavar="KEY=VALUE",
        help="覆盖配置项，可重复，例如 --set controller.type=position",
    )


def _add_run_opts(p: argparse.ArgumentParser) -> None:
    p.add_argument(
        "--plant",
        choices=["mujoco", "toy"],
        default="mujoco",
        help="toy 只用于检查流水线，不是物理仿真",
    )
    p.add_argument("--out", default=None, help="输出根目录，默认 outputs/")
    p.add_argument("--no-plot", action="store_true")
    p.add_argument("--skip-preflight", action="store_true", help="跳过运行前的 preflight")


def _add_rail_sim_opts(p: argparse.ArgumentParser, default_out: Path) -> None:
    p.add_argument("--out", type=Path, default=default_out, help=f"输出目录，默认 {default_out}")
    p.add_argument("--dt", type=float, choices=(0.0005, 0.001, 0.002), default=0.001)


def _add_record_opts(
    p: argparse.ArgumentParser,
    default_traj: Path,
    default_glb: Path,
    default_output: Path,
) -> None:
    p.add_argument("--trajectory", type=Path, default=default_traj)
    p.add_argument("--glb", type=Path, default=default_glb)
    p.add_argument("--output", type=Path, default=default_output)
    p.add_argument("--font", default=None, help="可选中文字体路径")


def _preflight_gate(cfg, skip: bool) -> bool:
    if skip:
        return True
    checks = run_preflight(cfg)
    bad = [c for c in checks if c.status in ("FAIL", "WARN")]
    if has_failures(checks):
        print(format_report(checks), file=sys.stderr)
        print(
            "\npreflight 有 FAIL，已中止。修复后重试，或用 --skip-preflight 强制运行。",
            file=sys.stderr,
        )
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
    keys = [
        "first_contact_left_s",
        "first_contact_right_s",
        "contact_time_diff_s",
        "peak_touch_left_N",
        "peak_touch_right_N",
        "peak_force_rise_rate_Nps",
        "force_diff_rms_N",
        "slip_max_m",
        "slip_final_m",
        "friction_utilization_max",
        "motor_peak_torque_Nm",
        "ground_contact",
        "force_trip",
        "held_at_end",
    ]
    print(f"输出目录: {res.out_dir}")
    for k in keys:
        v = s.get(k)
        print(f"  {k:28s} {v if not isinstance(v, float) else round(v, 5)}")


def _cmd_run(args) -> int:
    from .sim import run

    cfg = load_config(args.config, args.overrides)
    if not _preflight_gate(cfg, args.skip_preflight):
        return 2
    res = run(cfg, args.plant, out_root=args.out, make_plot=not args.no_plot, overrides=args.overrides)
    _print_summary(res)
    return 0


def _cmd_sweep(args) -> int:
    from .sim import sweep

    cfg = load_config(args.config, args.overrides)
    if not _preflight_gate(cfg, args.skip_preflight):
        return 2
    values = [yaml.safe_load(v) for v in args.values]
    parse_override(f"{args.param}=0")  # 仅校验键名格式
    sweep_dir, table = sweep(
        args.config, args.overrides, args.param, values, args.plant, args.out, make_plot=not args.no_plot
    )
    with pd.option_context("display.width", 200, "display.max_columns", 20):
        print(table.to_string(index=False))
    print(f"\n汇总: {sweep_dir / 'sweep_summary.csv'}")
    return 0


def _cmd_plot(args) -> int:
    from .plot import plot_run

    run_dir = Path(args.run_dir)
    df = pd.read_csv(run_dir / "timeseries.csv")
    summary = json.loads((run_dir / "summary.json").read_text(encoding="utf-8"))
    out = plot_run(df, summary["meta"], run_dir / "plot.png", preset=args.preset)
    print(f"已写出 {out} 与 {out.with_suffix('.pdf')}")
    return 0


def _cmd_cad_sim(args) -> int:
    from .rail.hoist_catch import run_hoist_catch

    return 0 if run_hoist_catch(
        args.out,
        args.dt,
        rail_compliance=args.rail_compliance,
        descent_speed_mps=args.descent_speed,
        roll_offset_deg=args.roll_offset_deg,
        prebrake=args.prebrake,
    ) else 1


def _cmd_drone_sim(args) -> int:
    from .rail.drone_catch import run_drone_catch

    return 0 if run_drone_catch(
        args.out,
        args.dt,
        planner=args.planner,
        max_tilt_deg=args.max_tilt_deg,
        keepout_x_m=args.keepout_x,
        rail_compliance=args.rail_compliance,
        compensator=args.compensator,
        disturbed=args.disturbed,
        motor_tau_s=args.motor_tau,
    ) else 1


def _cmd_drone_bench(args) -> int:
    from .flight.benchmark import run_drone_benchmarks

    _, saved = run_drone_benchmarks(
        args.out,
        dt=args.dt,
        payload=args.payload,
        make_plot=not args.no_plot,
        preset=args.preset,
        render_scenes=args.render_scenes,
        glb=args.glb,
        font=args.font,
    )
    print(f"已写出评测报告: {args.out / 'summary.md'}")
    for path in saved:
        print(f"已写出图表: {path}")
    return 0


def _cmd_cad_plot(args) -> int:
    from .rail.forces_plot import plot_cad_forces

    for saved in plot_cad_forces(args.csv, args.output, export_pdf=True, preset=args.preset):
        print(f"已写出 {saved}")
    return 0


def _cmd_drone_plot(args) -> int:
    from .rail.forces_plot import plot_drone_catch

    for saved in plot_drone_catch(args.csv, args.output, preset=args.preset):
        print(f"已写出 {saved}")
    return 0


def _cmd_record_cad(args) -> int:
    from .rail.replay import record_hoist_demo

    output, preview = record_hoist_demo(args.trajectory, args.glb, args.output, args.font)
    print(f"{output}\n{preview}")
    return 0


def _cmd_record_drone(args) -> int:
    from .rail.replay import record_drone_demo

    output, preview = record_drone_demo(args.trajectory, args.glb, args.output, args.font)
    print(f"{output}\n{preview}")
    return 0


def _cmd_record_flight(args) -> int:
    from .flight.render import record_flight_benchmark, render_flight_scenes

    target_dir = args.bench_dir
    if args.payload == "both":
        required = [
            target_dir / sub / case / "trajectory.csv"
            for sub in ("bare_drone", "with_booster")
            for case in (
                "Case_3_Nominal_DragFlatSE3",
                "Case_5_Disturbed_DragFlatSE3",
                "Case_6_Disturbed_AdaptiveSE3",
                "Case_7_Disturbed_DOB_SE3",
            )
        ]
    else:
        sub = "bare_drone" if args.payload == "bare-drone" else "with_booster"
        if (target_dir / sub / "Case_3_Nominal_DragFlatSE3" / "trajectory.csv").is_file():
            target_dir = target_dir / sub
        required = [
            target_dir / case / "trajectory.csv"
            for case in (
                "Case_3_Nominal_DragFlatSE3",
                "Case_5_Disturbed_DragFlatSE3",
                "Case_6_Disturbed_AdaptiveSE3",
                "Case_7_Disturbed_DOB_SE3",
            )
        ]

    if not all(path.is_file() for path in required):
        print("缺少飞控评测轨迹数据，请先运行 `uv run towercatch drone-bench`。", file=sys.stderr)
        return 2
    for scene_path in render_flight_scenes(target_dir, glb=args.glb, font=args.font):
        print(scene_path)
    if not args.scenes_only:
        output, preview = record_flight_benchmark(target_dir, args.glb, args.output, args.font)
        print(f"{output}\n{preview}")
    return 0


def main(argv: list[str] | None = None) -> int:
    root = project_root()
    parser = argparse.ArgumentParser(
        prog="towercatch",
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    sub = parser.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("preflight", help="仿真前检查（几何、摩擦承载、参数一致性）")
    _add_common(p)
    p.set_defaults(func=_cmd_preflight)

    p = sub.add_parser("run", help="运行一次早期壳体夹持仿真")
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
    p.add_argument("--preset", choices=VALID_PRESETS, default=DEFAULT_PRESET, help="maniplot 风格预设")
    p.set_defaults(func=_cmd_plot)

    p = sub.add_parser("cad-sim", help="运行 CAD 吊绳支脚落轨接载仿真")
    _add_rail_sim_opts(p, root / "outputs" / "cad_demo")
    p.add_argument("--rail-compliance", action="store_true")
    p.add_argument("--descent-speed", type=float, default=0.2)
    p.add_argument("--roll-offset-deg", type=float, default=0.0)
    p.add_argument("--prebrake", action="store_true", help="接触轨道前用缓冲垫摩擦减速")
    p.set_defaults(func=_cmd_cad_sim)

    p = sub.add_parser("drone-sim", help="运行四旋翼携一级火箭落轨接载仿真")
    _add_rail_sim_opts(p, root / "outputs" / "drone_demo")
    p.add_argument("--planner", choices=("min-snap", "convex"), default="min-snap")
    p.add_argument("--max-tilt-deg", type=float, default=12.0)
    p.add_argument("--keepout-x", type=float, default=1.18)
    p.add_argument("--rail-compliance", action="store_true")
    p.add_argument("--compensator", choices=("none", "adaptive", "dob"), default="none")
    p.add_argument("--disturbed", action="store_true")
    p.add_argument("--motor-tau", type=float, default=0.0)
    p.set_defaults(func=_cmd_drone_sim)

    default_glb = root / "cad" / "exports" / "TowerCatch_parallel.glb"

    p = sub.add_parser("drone-bench", help="运行无塔架四旋翼飞控消融与抗扰评测套件")
    _add_rail_sim_opts(p, root / "outputs" / "drone_benchmarks")
    p.add_argument(
        "--payload",
        choices=("both", "with-booster", "bare-drone"),
        default="both",
        help="评测载荷构型：both（裸机 vs 携箭对照）/ with-booster / bare-drone",
    )
    p.add_argument("--no-plot", action="store_true")
    p.add_argument("--preset", choices=VALID_PRESETS, default=DEFAULT_PRESET, help="maniplot 风格预设")
    p.add_argument("--render-scenes", action="store_true", help="同时渲染 3D 空间航迹场景图")
    p.add_argument("--glb", type=Path, default=default_glb, help="CAD 总装 GLB 路径（不存在时自动回退）")
    p.add_argument("--font", default=None, help="可选中文字体路径")
    p.set_defaults(func=_cmd_drone_bench)

    p = sub.add_parser("cad-plot", help="绘制 CAD 支脚落轨受力对照图（双导出 PDF + PNG）")
    p.add_argument("--csv", type=Path, default=root / "outputs" / "cad_demo" / "trajectory.csv")
    p.add_argument("--output", type=Path, default=root / "outputs" / "cad_demo" / "contact_forces.png")
    p.add_argument("--preset", choices=VALID_PRESETS, default=DEFAULT_PRESET, help="maniplot 风格预设")
    p.add_argument("--pdf", action="store_true", help="兼容保留参数（默认已同时导出 PDF）")
    p.set_defaults(func=_cmd_cad_plot)

    p = sub.add_parser("drone-plot", help="绘制四旋翼携箭追踪、推力与载荷转移图（双导出 PDF + PNG）")
    p.add_argument("--csv", type=Path, default=root / "outputs" / "drone_demo" / "trajectory.csv")
    p.add_argument("--output", type=Path, default=root / "outputs" / "drone_demo" / "flight_and_forces.png")
    p.add_argument("--preset", choices=VALID_PRESETS, default=DEFAULT_PRESET, help="maniplot 风格预设")
    p.set_defaults(func=_cmd_drone_plot)

    p = sub.add_parser("record-cad", help="录制 CAD 吊绳接载双视角演示视频")
    _add_record_opts(
        p,
        root / "outputs" / "cad_demo" / "trajectory.csv",
        default_glb,
        root / "assets" / "demo" / "towercatch.mp4",
    )
    p.set_defaults(func=_cmd_record_cad)

    p = sub.add_parser("record-drone", help="录制四旋翼携箭接载双视角演示视频")
    _add_record_opts(
        p,
        root / "outputs" / "drone_demo" / "trajectory.csv",
        default_glb,
        root / "assets" / "demo" / "drone_catch.mp4",
    )
    p.set_defaults(func=_cmd_record_drone)

    p = sub.add_parser("record-flight", help="渲染无塔架飞控测评 3D 空间航迹图与对比视频")
    p.add_argument("--bench-dir", type=Path, default=root / "outputs" / "drone_benchmarks")
    p.add_argument(
        "--payload",
        choices=("both", "with-booster", "bare-drone"),
        default="both",
        help="渲染构型：both（双构型同屏对照）/ with-booster / bare-drone",
    )
    p.add_argument("--glb", type=Path, default=default_glb)
    p.add_argument("--output", type=Path, default=root / "outputs" / "drone_benchmarks" / "drone_bench.mp4")
    p.add_argument("--scenes-only", action="store_true", help="仅渲染静态 3D 场景图，不编码 MP4")
    p.add_argument("--font", default=None, help="可选中文字体路径")
    p.set_defaults(func=_cmd_record_flight)

    from .fullscale.cli import register_fullscale_subcommands

    register_fullscale_subcommands(sub, root / "outputs")

    args = parser.parse_args(argv)
    try:
        return args.func(args)
    except ConfigError as exc:
        print(f"配置错误: {exc}", file=sys.stderr)
        return 2
    except (ValueError, RuntimeError) as exc:
        print(f"运行或参数错误: {exc}", file=sys.stderr)
        return 2
    except ModuleNotFoundError as exc:
        if exc.name == "mujoco":
            print("未安装 mujoco：请先 `uv sync`；或加 --plant toy 仅检查流水线。", file=sys.stderr)
            return 2
        if exc.name in ("cvxpy", "clarabel"):
            print(
                f"缺少可选依赖 {exc.name}：请运行 `uv sync --extra fullscale` "
                "安装全尺寸或桌面级凸优化制导求解器。",
                file=sys.stderr,
            )
            return 2
        if exc.name == "imageio":
            print(
                "缺少可选依赖 imageio：请运行 `uv sync --extra media` 安装 GIF 编码支持。",
                file=sys.stderr,
            )
            return 2
        raise
