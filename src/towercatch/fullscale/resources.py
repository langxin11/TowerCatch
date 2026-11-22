"""Locate and stage full-scale Mechazilla MJCF, STL meshes, and PBR textures.

Supports both an editable source checkout (``simulation/mjcf/fullscale/``) and an
installed wheel where assets are bundled under ``towercatch/_resources/fullscale/``.
"""

from __future__ import annotations

from contextlib import contextmanager
from importlib import resources as importlib_resources
from pathlib import Path
import shutil
import tempfile
from typing import Iterator

from ..config import project_root

SCENE_XML_NAME = "mechazilla_scene.xml"
REQUIRED_MESHES = ("gridfin_waffle.stl", "raptor_bell.stl")
REQUIRED_TEXTURES = (
    "booster_steel.png",
    "gulf_water.png",
    "interstage_vent.png",
    "rail_pad.png",
    "starbase_pad.png",
    "steel_truss.png",
)


def _source_bundle_dir() -> Path | None:
    candidate = project_root() / "simulation" / "mjcf" / "fullscale"
    if (candidate / SCENE_XML_NAME).is_file():
        return candidate
    return None


def _packaged_bundle_traversable():
    traversable = importlib_resources.files("towercatch").joinpath("_resources", "fullscale")
    if traversable.joinpath(SCENE_XML_NAME).is_file():
        return traversable
    return None


def _copy_traversable_tree(src, dst: Path) -> None:
    dst.mkdir(parents=True, exist_ok=True)
    for child in src.iterdir():
        target = dst / child.name
        if child.is_dir():
            _copy_traversable_tree(child, target)
        else:
            with child.open("rb") as fin, target.open("wb") as fout:
                shutil.copyfileobj(fin, fout)


def stage_scene_bundle(dest_dir: Path, scene_xml: Path | None = None) -> Path:
    """Copy a self-contained full-scale scene bundle (XML + meshes + textures) into ``dest_dir``."""
    dest = Path(dest_dir).resolve()
    dest.mkdir(parents=True, exist_ok=True)

    if scene_xml is not None:
        xml_src = Path(scene_xml).resolve()
        if not xml_src.is_file():
            raise FileNotFoundError(f"Full-scale scene XML not found: {xml_src}")
        src_root = xml_src.parent
        shutil.copy2(xml_src, dest / xml_src.name)
        for sub in ("meshes", "textures"):
            sub_dir = src_root / sub
            if sub_dir.is_dir():
                shutil.copytree(sub_dir, dest / sub, dirs_exist_ok=True)
        return dest / xml_src.name

    src_dir = _source_bundle_dir()
    if src_dir is not None:
        shutil.copy2(src_dir / SCENE_XML_NAME, dest / SCENE_XML_NAME)
        for sub in ("meshes", "textures"):
            sub_dir = src_dir / sub
            if sub_dir.is_dir():
                shutil.copytree(sub_dir, dest / sub, dirs_exist_ok=True)
        return dest / SCENE_XML_NAME

    pkg = _packaged_bundle_traversable()
    if pkg is not None:
        _copy_traversable_tree(pkg, dest)
        return dest / SCENE_XML_NAME

    raise FileNotFoundError(
        "Unable to locate full-scale Mechazilla scene resources in source tree "
        "(simulation/mjcf/fullscale/) or installed package (towercatch/_resources/fullscale/)."
    )


def verify_bundle_files(bundle_dir: Path) -> list[str]:
    """Return a list of any missing required files relative to ``bundle_dir``."""
    missing: list[str] = []
    if not (bundle_dir / SCENE_XML_NAME).is_file():
        missing.append(SCENE_XML_NAME)
    for name in REQUIRED_MESHES:
        if not (bundle_dir / "meshes" / name).is_file():
            missing.append(f"meshes/{name}")
    for name in REQUIRED_TEXTURES:
        if not (bundle_dir / "textures" / name).is_file():
            missing.append(f"textures/{name}")
    return missing


@contextmanager
def resolved_scene_xml(scene_xml: Path | None = None) -> Iterator[Path]:
    """Yield an on-disk path to ``mechazilla_scene.xml`` with sibling ``meshes/`` and ``textures/``.

    Never mutates ``site-packages`` and does not depend on the current working directory.
    """
    if scene_xml is not None:
        resolved = Path(scene_xml).resolve()
        if not resolved.is_file():
            raise FileNotFoundError(f"Full-scale scene XML not found: {resolved}")
        yield resolved
        return

    src_dir = _source_bundle_dir()
    if src_dir is not None:
        yield (src_dir / SCENE_XML_NAME).resolve()
        return

    pkg = _packaged_bundle_traversable()
    if pkg is not None:
        with tempfile.TemporaryDirectory(prefix="towercatch_fullscale_") as tmp:
            staged = stage_scene_bundle(Path(tmp))
            yield staged
        return

    raise FileNotFoundError(
        "Unable to locate full-scale Mechazilla scene resources in source tree "
        "(simulation/mjcf/fullscale/) or installed package (towercatch/_resources/fullscale/)."
    )
