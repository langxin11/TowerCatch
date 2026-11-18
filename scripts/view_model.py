"""TowerCatch 交互式 MuJoCo 可视化启动脚本。

运行方式：
    uv run python scripts/view_model.py
    uv run python scripts/view_model.py --mjcf simulation/mjcf/towercatch_minimal.xml
    uv run python scripts/view_model.py --gfx web --port 8080
    uv run python scripts/view_model.py --backend classic --keyframe parallel
"""

from __future__ import annotations

import argparse
import shutil
import subprocess
import sys
from pathlib import Path


def build_viewer_command(
    xml_path: Path,
    backend: str = "studio",
    gfx: str | None = None,
    port: int | None = None,
    hot_reload: str = "model",
) -> list[str]:
    if backend == "classic":
        return [sys.executable, "-m", "mujoco.viewer", "--mjcf", str(xml_path)]
    if backend != "studio":
        raise ValueError(f"Unsupported viewer backend: {backend}")

    python_path = Path(sys.executable)
    for name in ("mujoco-studio.exe", "mujoco-studio"):
        candidate = python_path.with_name(name)
        if candidate.is_file():
            studio_path = str(candidate)
            break
    else:
        studio_path = shutil.which("mujoco-studio")

    command = [studio_path] if studio_path else ["uv", "run", "mujoco-studio"]
    command.append(str(xml_path))
    if gfx is not None:
        command.extend(["--gfx", gfx])
    if port is not None:
        command.extend(["--port", str(port)])
    if hot_reload:
        command.extend(["--hot_reload", hot_reload])
    return command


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
    parser.add_argument(
        "--backend",
        choices=["studio", "classic"],
        default="studio",
        help="交互式查看器，默认使用 MuJoCo 4.0 Studio，可切换为经典 Viewer",
    )
    parser.add_argument(
        "--gfx",
        choices=["opengl", "vulkan", "web"],
        default=None,
        help="可选的 Studio 图形后端，web 用于浏览器串流",
    )
    parser.add_argument("--port", type=int, default=None, help="Studio Web Viewer 的可选端口")
    parser.add_argument("--hot-reload", default="model", help="Studio 热重载模式，传入空字符串关闭")
    args = parser.parse_args()

    xml_path = Path(args.mjcf).resolve()
    if not xml_path.exists():
        print(f"错误: 找不到 MJCF 文件: {xml_path}", file=sys.stderr)
        return 1

    viewer = "MuJoCo Studio" if args.backend == "studio" else "MuJoCo 经典 Viewer"
    print(f"TowerCatch | {viewer}")
    print(f"模型文件  {xml_path}")
    print(f"关键帧    {args.keyframe}", flush=True)

    return subprocess.run(
        build_viewer_command(
            xml_path, backend=args.backend, gfx=args.gfx, port=args.port, hot_reload=args.hot_reload
        )
    ).returncode


if __name__ == "__main__":
    sys.exit(main())
