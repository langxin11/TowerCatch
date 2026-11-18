"""Tests for pluggable MuJoCo MjSpec arena, tower, booster, and quadrotor submodules."""

from __future__ import annotations

import warnings

import numpy as np
import pytest

from towercatch.modules import (
    BOOSTER_MASS,
    DRONE_MASS,
    SceneAssemblyConfig,
    compose_sim_spec,
    make_arena_spec,
    make_booster_spec,
    make_quadrotor_spec,
    make_tower_spec,
)


def test_standalone_submodules_compile_cleanly():
    pytest.importorskip("mujoco")
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        for builder in (make_arena_spec, make_tower_spec, make_booster_spec, make_quadrotor_spec):
            spec = builder()
            model = spec.compile()
            assert model.nbody >= 1
    assert len(caught) == 0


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
