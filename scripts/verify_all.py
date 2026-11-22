"""TowerCatch 一键完整验证流水线。

支持两种验证配置：
  - ``--profile core``（默认，保持历史兼容）：
      1. Ruff 全仓静态检查（src, tests, scripts, cad）
      2. Preflight 壳体夹持物理与几何自洽检查
      3. Core Pytest 回归测试（全部既有 105 项 + 轻量全尺寸资源/CLI测试，跳过需可选求解器/媒体项）
      4. CLI 早期夹持基准闭环冒烟（临时目录）
  - ``--profile full``（完整融合验收）：
      1. Ruff 全仓静态检查
      2. Preflight 自检
      3. 全量 Pytest（原有测试 + 全部 fullscale 6-DOF 凸优化/接触/绘图/渲染测试；加 ``--strict`` 禁止 skip）
      4. CLI 早期夹持闭环冒烟 + 全尺寸 6-DOF CLI 端到端冒烟（含绘图与按需渲染）
      5. 文档大小写敏感断链与保护锚点检查（``scripts/check_docs.py``）
      6. 源项目迁移与知识保全核验（``scripts/check_migration.py``）

运行方式：
    uv run python scripts/verify_all.py
    uv run --extra fullscale --extra media python scripts/verify_all.py --profile full --strict
"""

from __future__ import annotations

import argparse
from pathlib import Path
import subprocess
import sys
import tempfile
import time

REPO_ROOT = Path(__file__).resolve().parents[1]


def run_step(name: str, cmd: list[str], *, forbid_skipped: bool = False) -> bool:
    print(f"\n{'=' * 60}\n>> 执行: {name}\n   命令: {' '.join(cmd)}\n{'=' * 60}")
    t0 = time.perf_counter()
    if forbid_skipped:
        ret = subprocess.run(cmd, cwd=REPO_ROOT, capture_output=True, text=True)
        if ret.stdout:
            print(ret.stdout, end="")
        if ret.stderr:
            print(ret.stderr, file=sys.stderr, end="")
        combined = f"{ret.stdout}\n{ret.stderr}"
        has_skipped = " skipped" in combined.lower()
    else:
        ret = subprocess.run(cmd, cwd=REPO_ROOT)
        has_skipped = False
    dt = time.perf_counter() - t0
    if ret.returncode == 0 and not has_skipped:
        print(f">> [PASS] {name} 成功 (耗时 {dt:.2f} s)")
        return True
    if has_skipped:
        print(f">> [FAIL] {name} 在 --strict 模式下出现 skipped 测试！(耗时 {dt:.2f} s)")
    else:
        print(f">> [FAIL] {name} 失败 (返回码 {ret.returncode}, 耗时 {dt:.2f} s)")
    return False


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--profile",
        choices=("core", "full"),
        default="core",
        help="core（默认核心回归）或 full（含全尺寸 6-DOF 求解、接触、绘图、渲染与文档保全）",
    )
    parser.add_argument(
        "--render",
        choices=("optional", "required", "skip"),
        default="optional",
        help="full profile 下全尺寸离屏渲染策略（默认 optional）",
    )
    parser.add_argument(
        "--strict",
        action="store_true",
        help="严格模式：full profile 下不允许任何 pytest 用例被 skip",
    )
    args = parser.parse_args(argv)

    t_start = time.perf_counter()
    with tempfile.TemporaryDirectory(prefix="towercatch_verify_") as tmp_dir:
        tmp_path = Path(tmp_dir)
        legacy_out = tmp_path / "legacy_run"
        sixdof_out = tmp_path / "fullscale_sixdof"

        ruff_cmd = [sys.executable, "-m", "ruff", "check", "src", "tests", "scripts", "cad"]
        if args.profile == "core":
            steps: list[tuple[str, list[str], bool]] = [
                ("Ruff 全仓静态检查", ruff_cmd, False),
                ("Preflight 壳体夹持物理自洽检查", [sys.executable, "-m", "towercatch", "preflight"], False),
                (
                    "Pytest 核心回归测试",
                    [sys.executable, "-m", "pytest", "-q", "-m", "not solver and not render"],
                    False,
                ),
                (
                    "CLI 基准闭环冒烟（临时目录）",
                    [sys.executable, "-m", "towercatch", "run", "--out", str(legacy_out), "--no-plot"],
                    False,
                ),
            ]
        else:
            pytest_cmd = [sys.executable, "-m", "pytest", "-q"]
            if args.render == "skip":
                pytest_cmd.extend(["-m", "not render"])

            steps = [
                ("Ruff 全仓静态检查", ruff_cmd, False),
                ("Preflight 壳体夹持物理自洽检查", [sys.executable, "-m", "towercatch", "preflight"], False),
                ("Pytest 全量回归与全尺寸 6-DOF 测试", pytest_cmd, bool(args.strict)),
                (
                    "CLI 早期夹持闭环冒烟（临时目录）",
                    [sys.executable, "-m", "towercatch", "run", "--out", str(legacy_out), "--no-plot"],
                    False,
                ),
                (
                    "CLI 全尺寸 6-DOF 仿真与持久化冒烟",
                    [sys.executable, "-m", "towercatch", "fullscale-6dof", "--out", str(sixdof_out)],
                    False,
                ),
                (
                    "CLI 全尺寸论文图表导出冒烟（IEEE + 中文）",
                    [
                        sys.executable,
                        "-m",
                        "towercatch",
                        "fullscale-plot",
                        "--run",
                        str(sixdof_out),
                        "--preset",
                        "both",
                    ],
                    False,
                ),
            ]
            if args.render != "skip":
                rec_cmd = [
                    sys.executable,
                    "-m",
                    "towercatch",
                    "record-fullscale",
                    "--run",
                    str(sixdof_out),
                    "--width",
                    "480",
                    "--height",
                    "270",
                ]
                if args.render == "required":
                    rec_cmd.append("--require-render")
                steps.append(("CLI 全尺寸离屏分镜与 GIF 渲染冒烟", rec_cmd, False))

            steps.extend(
                [
                    ("文档断链与保护锚点核验", [sys.executable, "scripts/check_docs.py"], False),
                    ("源项目迁移与知识保全核验", [sys.executable, "scripts/check_migration.py"], False),
                ]
            )

        results = []
        for name, cmd, forbid_skipped in steps:
            ok = run_step(name, cmd, forbid_skipped=forbid_skipped)
            results.append((name, ok))
            if not ok:
                print("\n" + "!" * 60)
                print(f"验证流水线在步骤 [{name}] 中断！请检查上方错误输出。")
                print("!" * 60)
                return 1

    total_time = time.perf_counter() - t_start
    print("\n" + "=" * 60)
    print(f"TowerCatch 验证流水线（profile={args.profile}）全部通过！")
    print(f"总耗时: {total_time:.2f} s")
    for name, ok in results:
        status = "[PASS]" if ok else "[FAIL]"
        print(f"  {status} {name}")
    print("=" * 60)
    return 0


if __name__ == "__main__":
    sys.exit(main())
