"""TowerCatch 一键完整验证流水线。

按顺序执行：
1. Ruff 全仓静态检查（src, tests, scripts, cad）
2. Preflight 壳体夹持物理与几何自洽检查
3. Pytest 全套回归测试（壳体夹持 + CAD 支脚落轨 + 四旋翼接载）
4. CLI 基准闭环冒烟验证（使用临时目录，不在 outputs/ 下留存临时产物）

运行方式：
    uv run python scripts/verify_all.py
"""

from __future__ import annotations

import subprocess
import sys
import tempfile
import time


def run_step(name: str, cmd: list[str]) -> bool:
    print(f"\n{'=' * 60}\n>> 执行: {name}\n   命令: {' '.join(cmd)}\n{'=' * 60}")
    t0 = time.perf_counter()
    ret = subprocess.run(cmd)
    dt = time.perf_counter() - t0
    if ret.returncode == 0:
        print(f">> [PASS] {name} 成功 (耗时 {dt:.2f} s)")
        return True
    print(f">> [FAIL] {name} 失败 (返回码 {ret.returncode}, 耗时 {dt:.2f} s)")
    return False


def main() -> int:
    t_start = time.perf_counter()
    with tempfile.TemporaryDirectory() as tmp_dir:
        steps = [
            ("Ruff 全仓静态检查", [sys.executable, "-m", "ruff", "check", "src", "tests", "scripts", "cad"]),
            ("Preflight 壳体夹持物理自洽检查", [sys.executable, "-m", "towercatch", "preflight"]),
            ("Pytest 全套回归测试", [sys.executable, "-m", "pytest", "-q"]),
            (
                "CLI 基准闭环冒烟（临时目录）",
                [sys.executable, "-m", "towercatch", "run", "--out", tmp_dir, "--no-plot"],
            ),
        ]

        results = []
        for name, cmd in steps:
            ok = run_step(name, cmd)
            results.append((name, ok))
            if not ok:
                print("\n" + "!" * 60)
                print(f"验证流水线在步骤 [{name}] 中断！请检查上方错误输出。")
                print("!" * 60)
                return 1

    total_time = time.perf_counter() - t_start
    print("\n" + "=" * 60)
    print("TowerCatch 验证流水线全部通过！")
    print(f"总耗时: {total_time:.2f} s")
    for name, ok in results:
        status = "[PASS]" if ok else "[FAIL]"
        print(f"  {status} {name}")
    print("=" * 60)
    return 0


if __name__ == "__main__":
    sys.exit(main())
