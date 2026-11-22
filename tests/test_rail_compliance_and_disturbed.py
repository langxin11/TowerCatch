"""Vertical rail compliance and disturbed SE(3) capture regressions."""

import json
from pathlib import Path
import warnings
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import pandas as pd
import pytest

from towercatch.modules import (
    BOOSTER_MASS, DRONE_MASS, SceneAssemblyConfig, compose_sim_spec, enrich_scene_xml,
)
from towercatch.rail import drone_catch, geometry as cad
from towercatch.rail.drone_catch import make_drone_model, run_drone_catch
from towercatch.rail.hoist_catch import (
    CLOSED, contact_loads, make_model, resolve_catch_addrs, run_hoist_catch,
)
from towercatch.rail.meshes import export_demo_meshes
from towercatch.rail.replay import make_scene


def test_compliant_rail_spec_compiles_with_zero_warnings_and_conserves_mass():
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        model = compose_sim_spec(SceneAssemblyConfig(rail_compliance=True)).compile()
    assert not caught
    assert (model.nbody, model.njnt, model.nq, model.nv, model.nu) == (7, 5, 11, 10, 6)
    for side in ("left", "right"):
        arm, carriage = model.body(f"arm_{side}"), model.body(f"rail_carriage_{side}")
        assert arm.subtreemass[0] == pytest.approx(5.0)
        assert arm.mass[0] == pytest.approx(4.4)
        assert carriage.mass[0] == pytest.approx(0.6)
        assert carriage.parentid[0] == arm.id
        assert model.site(f"rail_frame_{side}").bodyid[0] == carriage.id
        for geom in ("seat", "ramp_entry", "ramp_exit"):
            assert model.geom(f"{geom}_{side}").bodyid[0] == carriage.id
        assert model.geom(f"buffer_{side}").bodyid[0] == arm.id
        joint = model.joint(f"rail_slide_{side}")
        assert joint.type[0] == mujoco.mjtJoint.mjJNT_SLIDE
        np.testing.assert_array_equal(joint.axis, [0, 0, 1])
        np.testing.assert_allclose(joint.range, [-0.025, 0])
        assert joint.limited[0]
        assert joint.stiffness[0] == pytest.approx(12000.0)
        dof = int(joint.dofadr[0])
        assert model.dof_damping[dof] == pytest.approx(440.0)
        assert model.dof_armature[dof] == pytest.approx(0.02)


def test_custom_rail_parameters_reach_compiled_joints():
    cfg = SceneAssemblyConfig(
        rail_compliance=True, rail_stroke_m=0.018, rail_stiffness_Npm=15000, rail_damping_Nsm=500
    )
    model = compose_sim_spec(cfg).compile()
    for side in ("left", "right"):
        joint = model.joint(f"rail_slide_{side}")
        np.testing.assert_allclose(joint.range, [-0.018, 0])
        assert joint.stiffness[0] == pytest.approx(15000)
        assert model.dof_damping[int(joint.dofadr[0])] == pytest.approx(500)


@pytest.mark.parametrize("compliant", [False, True])
@pytest.mark.parametrize("with_drone", [False, True])
def test_capture_keyframes_match_compiled_joint_order(tmp_path, compliant, with_drone):
    mass = 1.12 * BOOSTER_MASS if with_drone else BOOSTER_MASS
    kwargs = dict(xml_dir=tmp_path, glb_path=tmp_path / "missing.glb", rail_compliance=compliant)
    xml = make_drone_model(**kwargs, booster_mass=mass) if with_drone else make_model(**kwargs)
    xml_path = tmp_path / "catch.xml"
    xml_path.write_text(xml, encoding="utf-8")
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    addrs = resolve_catch_addrs(model)
    assert model.nq == (11 if compliant else 9)
    assert addrs["hinge_qpos"] == ([0, 2] if compliant else [0, 1])
    assert addrs["hinge_dof"] == addrs["hinge_qpos"]
    assert addrs["free_qpos"] == addrs["free_dof"] == (4 if compliant else 2)
    assert addrs["hinge_ctrl"] == [0, 1]
    assert addrs["rotor_ctrl"] == ([2, 3, 4, 5] if with_drone else [])
    assert model.body("booster").mass[0] == pytest.approx(mass)
    assert model.key_qpos.shape == (3 if with_drone else 2, model.nq)
    for key in range(model.nkey):
        qpos = model.key_qpos[key]
        free = addrs["free_qpos"]
        np.testing.assert_array_equal(qpos[free + 3 : free + 7], [1, 0, 0, 0])
        seated = model.key(key).name == "seated"
        np.testing.assert_allclose(qpos[addrs["hinge_qpos"]], CLOSED if seated else 0.35)
        if compliant:
            total_mass = mass + (DRONE_MASS if with_drone else 0)
            slide = -min(0.025, (0.6 + 0.5 * total_mass) * 9.81 / 12000) if seated else 0.0
            np.testing.assert_allclose(qpos[addrs["slide_qpos"]], slide)
            if seated:
                assert qpos[free + 2] == pytest.approx(cad.SEATED_BOOSTER_Z * 0.001 + slide - 0.0005)
                data = mujoco.MjData(model)
                mujoco.mj_resetDataKeyframe(model, data, key)
                mujoco.mj_forward(model, data)
                feet = [model.geom(f"foot_{side}").id for side in ("left", "right")]
                tracks = [
                    [model.geom(f"{part}_{side}").id for part in ("seat", "ramp_entry", "ramp_exit")]
                    for side in ("left", "right")
                ]
                sites = [model.site(f"rail_frame_{side}").id for side in ("left", "right")]
                force, *_ = contact_loads(model, data, feet, tracks, sites, model.geom("ground").id)
                assert np.all(force > 0)
        else:
            assert addrs["slide_qpos"] is None


@pytest.mark.parametrize("compliant", [False, True])
def test_replay_fresh_spec_default_axis_and_compliant_world_positions(tmp_path, compliant):
    xml = compose_sim_spec(SceneAssemblyConfig(rail_compliance=compliant)).to_xml()
    root = ET.fromstring(xml)
    # Exercise MjSpec's omitted +Z default, rather than an older hand-authored XML.
    assert "axis" not in root.find(".//joint[@name='hinge_left']").attrib
    path = tmp_path / "fresh.xml"
    path.write_text(xml, encoding="utf-8")
    model = make_scene([], path)
    assert model.nq == (11 if compliant else 9)
    np.testing.assert_array_equal(model.joint("left").axis, [0, 0, 1])
    np.testing.assert_array_equal(model.joint("right").axis, [0, 0, -1])
    if compliant:
        physics = mujoco.MjModel.from_xml_string(xml)
        physics_data, replay_data = mujoco.MjData(physics), mujoco.MjData(model)
        for side, slide in (("left", -0.007), ("right", -0.013)):
            physics_data.qpos[physics.joint(f"rail_slide_{side}").qposadr] = slide
            replay_data.qpos[model.joint(f"rail_slide_{side}").qposadr] = slide
            physics_data.qpos[physics.joint(f"hinge_{side}").qposadr] = 0.2
            replay_data.qpos[model.joint(side).qposadr] = 0.2
        mujoco.mj_forward(physics, physics_data)
        mujoco.mj_forward(model, replay_data)
        for side, slide in (("left", -0.007), ("right", -0.013)):
            rail = replay_data.body(f"rail_{side}")
            assert rail.xpos[2] == pytest.approx(cad.HINGE_Z * 0.001 + slide)
            assert rail.xpos[2] + cad.RAIL_TOP_Z * 0.001 == pytest.approx(
                physics_data.site(f"rail_frame_{side}").xpos[2]
            )
            assert rail.xpos[2] + (cad.RAIL_TOP_Z - 6) * 0.001 == pytest.approx(
                physics_data.geom(f"seat_{side}").xpos[2]
            )


def test_split_rail_meshes_preserve_faces_and_refresh_shared_cache(tmp_path):
    glb = Path(__file__).resolve().parents[1] / "cad" / "exports" / "TowerCatch_parallel.glb"
    if not glb.is_file():
        pytest.skip("CAD assembly export is not available")
    original = export_demo_meshes(glb, tmp_path)
    original_bytes = {Path(mesh["file"]).name: Path(mesh["file"]).read_bytes() for mesh in original}
    split = export_demo_meshes(glb, tmp_path, split_rail_carriages=True)
    assert {mesh["body"] for mesh in split} == {
        "tower", "carriage", "left", "right", "rocket", "rail_left", "rail_right"
    }
    assert (tmp_path / "source_compliant.json").is_file()
    assert not (tmp_path / "source.json").exists()
    for side in ("left", "right"):
        original_faces = sum(
            (len(content) - 84) // 50 for name, content in original_bytes.items() if name.startswith(side)
        )
        split_faces = sum(
            (Path(mesh["file"]).stat().st_size - 84) // 50
            for mesh in split if mesh["body"] in (side, f"rail_{side}")
        )
        assert original_faces == split_faces
        assert any(mesh["body"] == f"rail_{side}" for mesh in split)
    assert export_demo_meshes(glb, tmp_path, split_rail_carriages=True) == split
    assert export_demo_meshes(glb, tmp_path) == original
    assert all((tmp_path / name).read_bytes() == content for name, content in original_bytes.items())
    xml = enrich_scene_xml(
        compose_sim_spec(SceneAssemblyConfig(rail_compliance=True)).to_xml(),
        xml_dir=tmp_path, glb_path=glb,
    )
    root = ET.fromstring(xml)
    mesh_files = {mesh.get("name"): mesh.get("file") for mesh in root.findall("asset/mesh")}
    for side in ("left", "right"):
        carriage = root.find(f".//body[@name='rail_carriage_{side}']")
        arm = root.find(f".//body[@name='arm_{side}']")
        rail_visuals = [
            geom for geom in carriage.findall("geom") if geom.get("name", "").startswith("cad_geom_")
        ]
        assert rail_visuals
        assert all(
            Path(mesh_files[geom.get("mesh")]).name.startswith(f"rail_{side}_") for geom in rail_visuals
        )
        arm_visuals = [geom for geom in arm.findall("geom") if geom.get("name", "").startswith("cad_geom_")]
        assert arm_visuals
        assert all(Path(mesh_files[geom.get("mesh")]).name.startswith(f"{side}_") for geom in arm_visuals)


def test_compliant_rail_reduces_energetic_asymmetric_impact(tmp_path):
    summaries = []
    for compliant in (False, True):
        out = tmp_path / ("soft" if compliant else "rigid")
        held = run_hoist_catch(out, rail_compliance=compliant, descent_speed_mps=0.45, roll_offset_deg=2.0)
        summary = json.loads((out / "summary.json").read_text(encoding="utf-8"))
        summaries.append(summary)
        assert bool(held) == summary["held"]
        assert summary["rail_compliance_enabled"] is compliant
        assert summary["descent_speed_mps"] == 0.45 and summary["roll_offset_deg"] == 2.0
    rigid, soft = summaries
    assert soft["held"] is True
    assert 0.0 < max(soft["rail_peak_stroke_mm"]) <= 25.0
    peak_keys = ["rail_vertical_force_peak_left", "rail_vertical_force_peak_right"]
    assert max(soft[k] for k in peak_keys) <= 0.80 * max(rigid[k] for k in peak_keys)
    df = pd.read_csv(tmp_path / "soft" / "trajectory.csv")
    tail = df[df.t >= 4.0]
    for side, short in enumerate(("l", "r")):
        col = f"rail_slide_{short}_mm"
        assert df[col].min() < 0  # Signed displacement; compression magnitudes in the summary.
        assert soft["rail_peak_stroke_mm"][side] == pytest.approx(-df[col].min())
        assert soft["rail_steady_stroke_mm"][side] == pytest.approx(-tail[col].mean())


def test_disturbed_drone_catch_with_compensator_and_motor_lag(tmp_path, monkeypatch):
    instances = []
    controller = drone_catch.flight_control
    applied_checks = []

    def checked_flight_control(data, *args, **kwargs):
        comp = kwargs.get("compensator")
        if comp is not None and comp.mode == "dob" and data.time > 0:
            model = kwargs["model"]
            ctrl = resolve_catch_addrs(model)["rotor_ctrl"]
            actual = drone_catch.MIXER @ data.ctrl[ctrl]
            assert comp._prev_collective == pytest.approx(actual[0])
            np.testing.assert_allclose(comp._prev_moment, actual[1:])
            applied_checks.append(data.time)
        return controller(data, *args, **kwargs)

    monkeypatch.setattr(drone_catch, "flight_control", checked_flight_control)

    class CheckedCompensator(drone_catch.DisturbanceCompensator):
        def __init__(self, mode):
            super().__init__(mode)
            self.frozen_steps = 0
            self.was_active = False
            self.touchdown_frozen = False
            instances.append(self)

        def pre_step(self, dt, ctrl_mass, ctrl_inertia, *args):
            if self.touchdown_frozen:
                assert dt == 0.0  # A brief contact loss must not restart the observer.
            if dt > 0:
                self.was_active = True
            elif self.was_active:
                self.touchdown_frozen = True
            assert ctrl_mass == pytest.approx(16.0)
            np.testing.assert_allclose(ctrl_inertia, [8.2332, 8.2332, 0.874])
            before = (self.force_hat.copy(), self.torque_hat.copy())
            result = super().pre_step(dt, ctrl_mass, ctrl_inertia, *args)
            if dt == 0:
                np.testing.assert_array_equal(self.force_hat, before[0])
                np.testing.assert_array_equal(self.torque_hat, before[1])
                self.frozen_steps += 1
            return result

        def post_step(self, dt, *args, **kwargs):
            before = (self.force_hat.copy(), self.torque_hat.copy())
            super().post_step(dt, *args, **kwargs)
            if dt == 0:
                np.testing.assert_array_equal(self.force_hat, before[0])
                np.testing.assert_array_equal(self.torque_hat, before[1])

    monkeypatch.setattr(drone_catch, "DisturbanceCompensator", CheckedCompensator)
    summaries = {}
    for mode in ("none", "dob", "adaptive"):
        out = tmp_path / mode
        held = run_drone_catch(
            out, rail_compliance=True, compensator=mode, disturbed=True, motor_tau_s=0.02
        )
        summary = json.loads((out / "summary.json").read_text(encoding="utf-8"))
        summaries[mode] = summary
        assert held is summary["held"]
        assert summary["booster_mass_kg"] == pytest.approx(13.44)
        assert summary["assembly_mass_kg"] == pytest.approx(17.44)
        assert summary["flight_tracking_frame"] == "shifted_com"
        df = pd.read_csv(out / "trajectory.csv")
        for setting, expected in {
            "rail_compliance_enabled": True, "compensator_mode": mode,
            "disturbed": True, "motor_tau_s": 0.02,
        }.items():
            assert summary[setting] == expected
            assert (df[setting] == expected).all()
        rotors = df[[f"rotor_{i}_N" for i in range(1, 5)]]
        assert summary["peak_rotor_thrust_N"] == pytest.approx(rotors.max().max())
        assert rotors.min().min() >= 0.0 and rotors.max().max() <= summary["rotor_limit_N"]
        np.testing.assert_allclose(rotors.sum(axis=1), df.drone_thrust_N)
        assert df.drone_thrust_N.iloc[0] == pytest.approx(16.0 * 9.81)
        assert 0.0 < max(summary["rail_peak_stroke_mm"]) <= 25.0
        if mode != "none":
            assert instances[-1].frozen_steps > 1
            assert instances[-1].touchdown_frozen

    assert summaries["none"]["held"] is False
    assert summaries["dob"]["held"] is True
    assert len(applied_checks) > 1
    for key in ("max_com_xy_error_m", "max_com_z_error_m"):
        assert summaries["dob"][key] < 0.35 * summaries["none"][key]
        assert summaries["adaptive"][key] < summaries["none"][key]


@pytest.mark.parametrize("kwargs, match", [
    ({"compensator": "invalid"}, "Unsupported compensator"),
    ({"motor_tau_s": -0.01}, "motor_tau_s"),
    ({"motor_tau_s": float("nan")}, "motor_tau_s"),
    ({"motor_tau_s": float("inf")}, "motor_tau_s"),
])
def test_drone_catch_rejects_invalid_compensator_or_lag(tmp_path, kwargs, match):
    with pytest.raises(ValueError, match=match):
        run_drone_catch(tmp_path / "invalid", **kwargs)
    assert not (tmp_path / "invalid").exists()


@pytest.mark.solver
def test_combined_convex_compliant_dob_disturbed_catch(tmp_path):
    pytest.importorskip("cvxpy")
    pytest.importorskip("clarabel")
    held = run_drone_catch(
        tmp_path,
        planner="convex",
        rail_compliance=True,
        compensator="dob",
        disturbed=True,
        motor_tau_s=0.02,
    )
    assert held is True
    summary = json.loads((tmp_path / "summary.json").read_text(encoding="utf-8"))
    assert summary["held"] is True
    assert summary["trajectory_profile"] == "convex_socp_approach"
    assert summary["final_load_on_rails_fraction"] == pytest.approx(1.0, abs=0.01)
    assert 0.0 < max(summary["rail_steady_stroke_mm"]) <= 25.0
