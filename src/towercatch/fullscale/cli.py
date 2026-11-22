"""CLI subcommand registration for full-scale 6-DOF Mechazilla workflows.

All solver, MuJoCo, plotting, and media imports stay deferred inside command handlers
so ``towercatch --help`` and existing bench commands remain fast and dependency-light.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys


def _resolve_out_path(path: Path) -> Path:
    return path.resolve()


def _cmd_fullscale_6dof(args) -> int:
    from .catch import MuJoCoCatchConfig
    from .pipeline import run_fullscale_6dof_pipeline

    out_dir = _resolve_out_path(args.out)
    cfg = MuJoCoCatchConfig(
        render_frames=bool(args.render or args.require_render),
        require_render=bool(args.require_render),
        scene_xml=args.scene_xml.resolve() if args.scene_xml is not None else None,
        font_path=args.font,
    )
    summary = run_fullscale_6dof_pipeline(
        out_dir,
        cfg=cfg,
        scvx_nodes=args.nodes,
        max_iters=args.max_iters,
        make_plots=bool(args.plot),
        plot_preset=args.preset,
        render=bool(args.render),
        require_render=bool(args.require_render),
    )
    scvx = summary["scvx_6dof"]
    mj = summary["mujoco_6dof_catch"]
    print(f"输出目录: {out_dir}")
    print(
        f"  SCvx: tf={scvx['tf_optimal_s']:.2f} s, fuel={scvx['scvx_6dof_fuel_kg']:.1f} kg, "
        f"rollout_pos_err={scvx['rollout_pos_err_m']*1000:.2f} mm, defect={scvx['final_defect_l1']:.2e}"
    )
    print(
        f"  MuJoCo: caught={mj['caught']}, latched={mj['latched']}, hull_scrape={mj['hull_scrape']}, "
        f"overload={mj['peak_overload_g']:.3f} g, render_status={mj['render_status']}"
    )
    return 0 if mj["caught"] else 1


def _cmd_fullscale_plot(args) -> int:
    from .plot import plot_from_run_dir

    run_dir = _resolve_out_path(args.run)
    out_dir = _resolve_out_path(args.out) if args.out is not None else run_dir
    saved = plot_from_run_dir(run_dir, out_dir, preset=args.preset)
    for path in saved:
        print(f"已写出 {path}")
    return 0


def _cmd_record_fullscale(args) -> int:
    from .render import render_run_artifacts

    run_dir = _resolve_out_path(args.run)
    out_dir = _resolve_out_path(args.out) if args.out is not None else run_dir
    res = render_run_artifacts(
        run_dir,
        out_dir,
        width=args.width,
        height=args.height,
        require_render=bool(args.require_render),
        make_gif=not args.no_gif,
        scene_xml=args.scene_xml.resolve() if args.scene_xml is not None else None,
        font_path=args.font,
    )
    if res["render_status"] != "ok":
        print(
            f"渲染状态: {res['render_status']} ({res['render_error']})",
            file=sys.stderr,
        )
        return 1 if args.require_render else 0
    if res["storyboard_path"]:
        print(res["storyboard_path"])
    if res["gif_path"]:
        print(res["gif_path"])
    return 0


def _cmd_build_fullscale_assets(args) -> int:
    from .visual_assets import build_all_visual_assets

    out_dir = _resolve_out_path(args.out)
    result = build_all_visual_assets(out_dir)
    print(json.dumps(result, indent=2, ensure_ascii=False))
    return 0


def register_fullscale_subcommands(sub: argparse._SubParsersAction, default_out_root: Path) -> None:
    """Attach the four full-scale 6-DOF subcommands to the main ``towercatch`` CLI."""
    default_sixdof_dir = default_out_root / "fullscale" / "sixdof"
    default_assets_dir = default_out_root / "fullscale" / "generated_assets"

    p = sub.add_parser("fullscale-6dof", help="运行全尺寸 6-DOF 凸优化（LCvx+SCvx）与 MuJoCo 接触仿真")
    p.add_argument(
        "--out", type=Path, default=default_sixdof_dir, help=f"输出目录，默认 {default_sixdof_dir}"
    )
    p.add_argument("--nodes", type=int, default=28, help="SCvx 离散节点数，默认 28")
    p.add_argument("--max-iters", type=int, default=8, help="SCvx 最大迭代次数，默认 8")
    p.add_argument("--plot", action="store_true", help="仿真后直接导出论文级图表")
    p.add_argument(
        "--preset",
        choices=("ieee", "cn_thesis", "both"),
        default="both",
        help="配合 --plot 使用的图表预设，默认 both",
    )
    p.add_argument("--render", action="store_true", help="仿真时尝试渲染分镜与 GIF（失败自动降级）")
    p.add_argument("--require-render", action="store_true", help="强制要求渲染成功，失败返回非零退出码")
    p.add_argument("--scene-xml", type=Path, default=None, help="可选自定义全尺寸 MJCF 路径")
    p.add_argument("--font", default=None, help="可选分镜标题字体路径")
    p.set_defaults(func=_cmd_fullscale_6dof)

    p = sub.add_parser("fullscale-plot", help="从已保存的全尺寸 6-DOF 运行目录导出 IEEE / 中文论文图")
    p.add_argument(
        "--run", type=Path, default=default_sixdof_dir, help=f"输入运行目录，默认 {default_sixdof_dir}"
    )
    p.add_argument("--out", type=Path, default=None, help="图表输出目录，默认写回 --run 目录")
    p.add_argument(
        "--preset",
        choices=("ieee", "cn_thesis", "both"),
        default="both",
        help="绘图预设：ieee / cn_thesis / both",
    )
    p.set_defaults(func=_cmd_fullscale_plot)

    p = sub.add_parser("record-fullscale", help="从已保存的全尺寸 6-DOF 轨迹离线渲染分镜图与 GIF")
    p.add_argument(
        "--run", type=Path, default=default_sixdof_dir, help=f"输入运行目录，默认 {default_sixdof_dir}"
    )
    p.add_argument("--out", type=Path, default=None, help="渲染产物输出目录，默认写回 --run 目录")
    p.add_argument("--width", type=int, default=960)
    p.add_argument("--height", type=int, default=540)
    p.add_argument("--no-gif", action="store_true", help="仅生成 2x2 分镜图，不编码 GIF")
    p.add_argument("--require-render", action="store_true", help="若渲染器不可用则返回非零退出码")
    p.add_argument("--scene-xml", type=Path, default=None, help="可选自定义全尺寸 MJCF 路径")
    p.add_argument("--font", default=None, help="可选分镜标题字体路径")
    p.set_defaults(func=_cmd_record_fullscale)

    p = sub.add_parser("build-fullscale-assets", help="生成全尺寸 PBR 贴图、STL 精模与 MJCF 到显式输出目录")
    p.add_argument(
        "--out", type=Path, default=default_assets_dir, help=f"输出目录，默认 {default_assets_dir}"
    )
    p.set_defaults(func=_cmd_build_fullscale_assets)
