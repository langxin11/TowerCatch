"""Tests for full-scale MJCF resource resolution, staging, and procedural asset generation."""

from __future__ import annotations

import pytest

from towercatch.fullscale.resources import (
    resolved_scene_xml,
    stage_scene_bundle,
    verify_bundle_files,
)
from towercatch.fullscale.visual_assets import build_all_visual_assets


@pytest.mark.fullscale
def test_resolved_scene_xml_compiles_in_mujoco():
    mujoco = pytest.importorskip("mujoco")

    with resolved_scene_xml() as xml_path:
        assert xml_path.is_file()
        assert verify_bundle_files(xml_path.parent) == []
        model = mujoco.MjModel.from_xml_path(str(xml_path))
        assert model.njnt >= 5


@pytest.mark.fullscale
def test_stage_scene_bundle_into_external_dir_with_spaces(tmp_path):
    mujoco = pytest.importorskip("mujoco")

    target_dir = tmp_path / "全尺寸 场景 副本"
    staged_xml = stage_scene_bundle(target_dir)
    assert staged_xml.is_file()
    assert verify_bundle_files(target_dir) == []
    model = mujoco.MjModel.from_xml_path(str(staged_xml))
    assert model.nbody > 1


@pytest.mark.fullscale
@pytest.mark.slow
def test_build_all_visual_assets_writes_to_explicit_dir(tmp_path):
    mujoco = pytest.importorskip("mujoco")

    out_dir = tmp_path / "generated_assets"
    info = build_all_visual_assets(out_dir)
    assert verify_bundle_files(out_dir) == []
    assert len(info["textures"]) == 6
    assert len(info["meshes"]) == 2
    model = mujoco.MjModel.from_xml_path(info["scene_xml"])
    assert model.ngeom > 20
