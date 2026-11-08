"""TowerCatch 交互式 MuJoCo 可视化启动脚本。

运行方式：
    uv run python scripts/view_model.py
    uv run python scripts/view_model.py --mjcf simulation/mjcf/towercatch_minimal.xml
    uv run python scripts/view_model.py --keyframe parallel
"""

from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path


def main() -> int:
    parser = argparse.ArgumentParser(description="启动 MuJoCo 交互式 Viewer 查看 TowerCatch 模型")
    parser.add_argument(
        "--mjcf",
        type=str,
        default="simulation/mjcf/towercatch_minimal.xml",
        help="MJCF 模型文件路径",
    )
    parser.add_argument(
        "--keyframe",
        type=str,
        default="open",
        choices=["open", "parallel"],
        help="初始关键帧: open (张开姿态) 或 parallel (平行对齐姿态)",
    )
    args = parser.parse_args()

    xml_path = Path(args.mjcf).resolve()
    if not xml_path.exists():
        print(f"错误: 找不到 MJCF 文件: {xml_path}", file=sys.stderr)
        return 1

    print("=" * 60)
    print("TowerCatch 交互式可视化 Viewer")
    print(f"模型文件: {xml_path}")
    print(f"关键帧:   {args.keyframe}")
    print("快捷键提示:")
    print("  [Space]  暂停/继续物理仿真")
    print("  [Back]   重置回初始状态")
    print("  [Ctrl+A] 自动对焦")
    print("  鼠标左键拖拽: 旋转视角; 鼠标右键拖拽: 平移视角; 滚轮: 缩放")
    print("=" * 60)

    cmd = ["uv", "run", "python", "-m", "mujoco.viewer", "--mjcf", str(xml_path)]
    return subprocess.run(cmd).returncode


if __name__ == "__main__":
    sys.exit(main())
