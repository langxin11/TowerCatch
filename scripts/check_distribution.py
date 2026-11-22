"""Validate sdist & wheel packaging and installed-mode execution outside the repository root."""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import subprocess
import sys
import tarfile
import tempfile
import zipfile

REPO_ROOT = Path(__file__).resolve().parents[1]

REQUIRED_BUNDLE_FILES = (
    "mechazilla_scene.xml",
    "meshes/gridfin_waffle.stl",
    "meshes/raptor_bell.stl",
    "textures/booster_steel.png",
    "textures/gulf_water.png",
    "textures/interstage_vent.png",
    "textures/rail_pad.png",
    "textures/starbase_pad.png",
    "textures/steel_truss.png",
)


def _find_latest(dist_dir: Path, suffix: str) -> Path:
    matches = sorted(dist_dir.glob(f"*{suffix}"), key=lambda p: p.stat().st_mtime, reverse=True)
    if not matches:
        raise FileNotFoundError(f"No {suffix} artifact found in {dist_dir}. Run `uv build` first.")
    return matches[0]


def check_sdist(sdist_path: Path) -> None:
    with tarfile.open(sdist_path, "r:gz") as tf:
        names = tf.getnames()
    for rel in REQUIRED_BUNDLE_FILES:
        needle = f"simulation/mjcf/fullscale/{rel}"
        if not any(name.endswith(needle) for name in names):
            raise AssertionError(f"sdist missing {needle}: {sdist_path}")


def check_wheel_contents(wheel_path: Path) -> None:
    with zipfile.ZipFile(wheel_path, "r") as zf:
        names = set(zf.namelist())
    for rel in REQUIRED_BUNDLE_FILES:
        needle = f"towercatch/_resources/fullscale/{rel}"
        if needle not in names:
            raise AssertionError(f"wheel missing {needle}: {wheel_path}")


def check_installed_outside_repo(wheel_path: Path) -> None:
    """Unpack wheel into an external Chinese+space temp path and verify installed-mode imports & MuJoCo."""
    with tempfile.TemporaryDirectory(prefix="towercatch_dist_") as tmp_root:
        work_dir = Path(tmp_root) / "仓库外 安装 验证 目录"
        site_dir = work_dir / "site_pkg"
        cwd_dir = work_dir / "运行 目录"
        site_dir.mkdir(parents=True)
        cwd_dir.mkdir(parents=True)

        with zipfile.ZipFile(wheel_path, "r") as zf:
            zf.extractall(site_dir)

        probe = f"""
import os, sys
from pathlib import Path

repo_root = Path({str(REPO_ROOT.resolve())!r}).resolve()
site_dir = Path({str(site_dir.resolve())!r}).resolve()
sys.path = [str(site_dir)] + [
    p for p in sys.path
    if p and Path(p).resolve() != repo_root and Path(p).resolve() != (repo_root / "src").resolve()
]

import towercatch
pkg_path = Path(towercatch.__file__).resolve()
assert str(pkg_path).startswith(str(site_dir)), f"Imported source tree instead of wheel: {{pkg_path}}"

import towercatch.fullscale
assert "cvxpy" not in sys.modules
assert "imageio" not in sys.modules

import mujoco
from towercatch.fullscale.resources import resolved_scene_xml, verify_bundle_files

with resolved_scene_xml() as xml_path:
    assert xml_path.is_file()
    assert verify_bundle_files(xml_path.parent) == []
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    assert model.njnt >= 5

from towercatch.cli import main
for cmd in ("fullscale-6dof", "fullscale-plot", "record-fullscale", "build-fullscale-assets"):
    try:
        main([cmd, "--help"])
    except SystemExit as exc:
        assert exc.code == 0, f"{{cmd}} --help failed with {{exc.code}}"

print("INSTALLED_WHEEL_OK", pkg_path)
"""
        env = dict(os.environ)
        env.pop("PYTHONPATH", None)
        res = subprocess.run(
            [sys.executable, "-c", probe],
            cwd=cwd_dir,
            env=env,
            capture_output=True,
            text=True,
        )
        if res.returncode != 0:
            raise AssertionError(
                f"Installed wheel check failed (rc={res.returncode}):\n"
                f"STDOUT:\n{res.stdout}\nSTDERR:\n{res.stderr}"
            )
        if "INSTALLED_WHEEL_OK" not in res.stdout:
            raise AssertionError(f"Unexpected wheel probe output:\n{res.stdout}")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dist", type=Path, default=REPO_ROOT / "dist")
    args = parser.parse_args(argv)

    dist_dir = args.dist.resolve()
    sdist = _find_latest(dist_dir, ".tar.gz")
    wheel = _find_latest(dist_dir, ".whl")

    check_sdist(sdist)
    check_wheel_contents(wheel)
    check_installed_outside_repo(wheel)
    print(
        f"[PASS] 分发包核验通过：sdist ({sdist.name}) 与 wheel ({wheel.name}) 均含完整全尺寸资产，"
        "仓库外中文空格目录安装态导入、MuJoCo 编译与 CLI 全部通过。"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
