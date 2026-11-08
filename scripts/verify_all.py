"""TowerCatch 一键完整验证流水线。

按顺序执行：
1. Preflight 静态几何与参数物理自洽性检查
2. Pytest 全套单元测试与 MuJoCo 冒烟测试
3. Ruff 代码风格与静态检查
4. Baseline 闭环仿真运行验证与结果摘要

运行方式：
    uv run python scripts/verify_all.py
"""

from __future__ import annotations

import subprocess
import sys
import time


def run_step(name: str, cmd: list[str]) -> bool:
    print(f"\n{'=' * 60}\n>> 执行: {name}\n   命令: {' '.join(cmd)}\n{'=' * 60}")
    t0 = time.perf_counter()
    ret = subprocess.run(cmd)
    dt = time.perf_counter() - t0
    if ret.returncode == 0:
        print(f">> [PASS] {name} 成功 (耗时 {dt:.2f} s)")
        return True
    else:
        print(f">> [FAIL] {name} 失败 (返回码 {ret.returncode}, 耗时 {dt:.2f} s)")
        return False


def main() -> int:
    t_start = time.perf_counter()
    steps = [
        ("Preflight 物理与几何自洽性检查", ["uv", "run", "towercatch", "preflight"]),
        ("Pytest 单元与冒烟测试集", ["uv", "run", "pytest"]),
        ("Ruff 代码规范静态检查", ["uv", "run", "ruff", "check", "src", "tests"]),
        ("MuJoCo 闭环基准场景运行", ["uv", "run", "towercatch", "run"]),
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
