"""Tests for pluggable MuJoCo MjSpec arena, tower, booster, and quadrotor submodules."""

from __future__ import annotations

from pathlib import Path
import warnings

import numpy as np
from PIL import Image
import pytest

from towercatch.modules import (
    BOOSTER_MASS,
    DRONE_MASS,
    SceneAssemblyConfig,
    compose_sim_spec,
    enrich_scene_xml,
    make_arena_spec,
    make_booster_spec,
    make_quadrotor_spec,
    make_tower_spec,
)

CAD_GLB = Path(__file__).resolve().parents[1] / "cad" / "exports" / "TowerCatch_parallel.glb"


def test_standalone_submodules_compile_cleanly():
    pytest.importorskip("mujoco")
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        for builder in (make_arena_spec, make_tower_spec, make_booster_spec, make_quadrotor_spec):
            spec = builder()
            model = spec.compile()
            assert model.nbody >= 1
    assert len(caught) == 0


@pytest.mark.parametrize(
    "cad_mode",
    [
        "disabled",
        "missing",
        pytest.param("available", marks=pytest.mark.skipif(not CAD_GLB.is_file(), reason="CAD GLB missing")),
    ],
)
def test_enrich_scene_xml_loads_visuals_and_preserves_physics(tmp_path, cad_mode):
    mujoco = pytest.importorskip("mujoco")
    spec = compose_sim_spec(SceneAssemblyConfig())
    original = spec.compile()
    qpos = [0.35, 0.35, 1.26, 0, 2.4275, 1, 0, 0, 0]
    xml = enrich_scene_xml(
        spec.to_xml(),
        xml_dir=tmp_path,
        glb_path=tmp_path / "missing.glb" if cad_mode == "missing" else CAD_GLB,
        include_cad_meshes=cad_mode != "disabled",
        keyframes=[("approach", qpos)],
    )
    xml_file = tmp_path / "catch.xml"
    xml_file.write_text(xml, encoding="utf-8")
    with Image.open(tmp_path / "meshes" / "concrete_apron.png") as apron:
        assert (apron.format, apron.mode, apron.size) == ("PNG", "RGB", (512, 512))
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        model = mujoco.MjModel.from_xml_path(str(xml_file))
    assert len(caught) == 0
    assert (model.nbody, model.njnt, model.nv, model.nu) == (
        original.nbody, original.njnt, original.nv, original.nu
    ) == (5, 3, 8, 6)
    assert [model.body(i).name for i in range(model.nbody)] == [
        original.body(i).name for i in range(original.nbody)
    ]
    np.testing.assert_array_equal(model.body_ipos, original.body_ipos)
    np.testing.assert_array_equal(model.body_subtreemass, original.body_subtreemass)
    assert model.texture("apron_tex").width[0] == 512
    assert model.nkey == 1 and model.key(0).name == "approach"
    np.testing.assert_array_equal(model.key_qpos[0], qpos)

    cad_geoms = [model.geom(i) for i in range(model.ngeom) if model.geom(i).name.startswith("cad_geom_")]
    assert bool(cad_geoms) == (cad_mode == "available")
    for geom in cad_geoms:
        assert geom.group[0] == 2 and geom.contype[0] == geom.conaffinity[0] == 0
    for name in (
        "shell",
        *(f"{part}_{side}" for side in ("left", "right")
          for part in ("seat", "ramp_entry", "ramp_exit", "buffer", "foot", "bracket")),
    ):
        proxy = model.geom(name)
        assert proxy.group[0] == (3 if cad_geoms else original.geom(name).group[0])
        assert proxy.contype[0] == proxy.conaffinity[0] == 1
    for name in ("drone_hub", "mount", *(f"boom_{i}" for i in range(1, 5))):
        assert model.geom(name).group[0] == 3


def test_compose_sim_spec_rejects_empty_craft():
    pytest.importorskip("mujoco")
    with pytest.raises(ValueError, match="with_quadrotor or with_booster"):
        compose_sim_spec(SceneAssemblyConfig(with_quadrotor=False, with_booster=False))


def test_all_pluggable_module_combinations():
    mujoco = pytest.importorskip("mujoco")

    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")

        # 1. Bare quadrotor (no tower, no booster)
        m_bare = compose_sim_spec(
            SceneAssemblyConfig(with_tower=False, with_quadrotor=True, with_booster=False)
        ).compile()
        assert [m_bare.body(i).name for i in range(m_bare.nbody)] == ["world", "drone"]
        assert float(m_bare.body("drone").subtreemass[0]) == pytest.approx(DRONE_MASS)
        np.testing.assert_allclose(m_bare.body_ipos[m_bare.body("drone").id], np.zeros(3), atol=1e-12)
        assert m_bare.njnt == 1 and m_bare.nv == 6 and m_bare.nu == 4

        # 2. Free-flight quadrotor + booster
        m_stack = compose_sim_spec(
            SceneAssemblyConfig(with_tower=False, with_quadrotor=True, with_booster=True)
        ).compile()
        assert [m_stack.body(i).name for i in range(m_stack.nbody)] == ["world", "booster", "drone"]
        assert int(m_stack.body("drone").parentid[0]) == m_stack.body("booster").id
        assert float(m_stack.body("booster").subtreemass[0]) == pytest.approx(BOOSTER_MASS + DRONE_MASS)
        assert m_stack.njnt == 1 and m_stack.nv == 6 and m_stack.nu == 4

        # 3. Tower + hoist booster (no quadrotor)
        m_hoist = compose_sim_spec(
            SceneAssemblyConfig(with_tower=True, with_quadrotor=False, with_booster=True)
        ).compile()
        assert m_hoist.njnt == 3 and m_hoist.nv == 8 and m_hoist.nu == 2
        for side in ("left", "right"):
            np.testing.assert_allclose(
                m_hoist.jnt_range[m_hoist.joint(f"hinge_{side}").id], [-0.02, 0.65], atol=1e-12
            )

        # 4. Tower + booster + quadrotor
        m_catch = compose_sim_spec(
            SceneAssemblyConfig(with_tower=True, with_quadrotor=True, with_booster=True)
        ).compile()
        assert float(m_catch.body("booster").subtreemass[0]) == pytest.approx(BOOSTER_MASS + DRONE_MASS)
        assert m_catch.njnt == 3 and m_catch.nv == 8 and m_catch.nu == 6

        # 5. Tower + bare quadrotor (e.g., tower inspection without booster)
        m_inspect = compose_sim_spec(
            SceneAssemblyConfig(with_tower=True, with_quadrotor=True, with_booster=False)
        ).compile()
        assert [m_inspect.body(i).name for i in range(m_inspect.nbody)] == [
            "world",
            "arm_left",
            "arm_right",
            "drone",
        ]
        assert float(m_inspect.body("drone").subtreemass[0]) == pytest.approx(DRONE_MASS)
        assert m_inspect.njnt == 3 and m_inspect.nv == 8 and m_inspect.nu == 6
        assert mujoco.mj_name2id(m_inspect, mujoco.mjtObj.mjOBJ_BODY, "booster") == -1

    assert len(caught) == 0
