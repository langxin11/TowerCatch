"""Track B3: tactile energy dissipation and two-stage foot-on-rail capture."""

import json

import numpy as np
import pytest

from towercatch.cli import main
from towercatch.config import load_config, resolve_path
from towercatch.mjcf_info import parse_mjcf
from towercatch.preflight import FAIL, WARN, format_report, run_preflight
from towercatch.sim import run
from towercatch.toy import ToyPlant

CONFIG = "configs/tactile_controlled_slip.yaml"


def test_oblique_curved_frictionless_buffer_excludes_vertical_normal_force():
    mj = pytest.importorskip("mujoco")
    from towercatch.rail.hoist_catch import buffer_contact_loads

    model = mj.MjModel.from_xml_string("""
        <mujoco>
          <option gravity="0 0 0" cone="elliptic"/>
          <default><geom friction="0 0 0" condim="1"/></default>
          <worldbody>
            <geom name="buffer_l" type="sphere" size=".1"/>
            <geom name="buffer_r" type="sphere" size=".1" pos="2 0 0"/>
            <body pos=".12 0 .12">
              <freejoint/>
              <geom name="shell" type="sphere" size=".1" mass="1"/>
            </body>
          </worldbody>
        </mujoco>
    """)
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    assert data.ncon == 1
    assert abs(data.contact[0].frame.reshape(3, 3)[0, 2]) > 0.5
    normal, friction = buffer_contact_loads(
        model, data, model.geom("shell").id,
        [model.geom("buffer_l").id, model.geom("buffer_r").id],
    )
    assert normal[0] > 0.0
    np.testing.assert_allclose(friction, 0.0, atol=1e-12)


def test_tactile_controlled_slip_preflight_and_toy_run(tmp_path):
    cfg = load_config(CONFIG)
    checks = run_preflight(cfg)
    assert not [check for check in checks if check.status in (FAIL, WARN)], format_report(checks)
    result = run(cfg, plant_kind="toy", out_root=tmp_path, make_plot=False)
    assert result.summary["held_at_end"] is True
    assert result.summary["load_transfer_actual"] == pytest.approx(1.0)
    assert result.summary["slip_energy_dissipated_J"] > 0


def test_tactile_controlled_slip_mujoco_outperforms_position_clamp(tmp_path):
    pytest.importorskip("mujoco")
    controlled = run(load_config(CONFIG), out_root=tmp_path, make_plot=False).summary
    position = run(load_config(CONFIG, ["controller.type=position"]),
                   out_root=tmp_path, make_plot=False).summary
    assert controlled["held_at_end"] is True
    assert controlled["load_transfer_actual"] == pytest.approx(1.0)
    assert 0.003 < controlled["slip_final_m"] <= 0.045
    assert controlled["slip_energy_dissipated_J"] > 0
    assert controlled["arrest_time_after_contact_s"] is not None
    assert controlled["peak_touch_total_N"] < position["peak_touch_total_N"]
    assert controlled["peak_force_rise_rate_Nps"] < position["peak_force_rise_rate_Nps"]


def test_two_stage_prebrake_reduces_rail_impact_and_releases_in_hold(tmp_path):
    pytest.importorskip("mujoco")
    from towercatch.rail.hoist_catch import run_hoist_catch

    out_no, out_pb = tmp_path / "no_prebrake", tmp_path / "prebrake"
    assert run_hoist_catch(out_no, descent_speed_mps=0.38, prebrake=False)
    assert run_hoist_catch(out_pb, descent_speed_mps=0.38, prebrake=True)
    no = json.loads((out_no / "summary.json").read_text(encoding="utf-8"))
    pb = json.loads((out_pb / "summary.json").read_text(encoding="utf-8"))
    assert pb["held"] is True
    assert pb["prebrake_enabled"] is True and no["prebrake_enabled"] is False
    assert pb["first_rail_contact_speed_mps"] < no["first_rail_contact_speed_mps"]
    assert max(pb[f"rail_vertical_force_peak_{side}"] for side in ("left", "right")) < max(
        no[f"rail_vertical_force_peak_{side}"] for side in ("left", "right"))
    assert pb["prebrake_dissipated_J"] > 0
    assert pb["prebrake_peak_normal_N"] > 0
    assert pb["hold_buffer_max_normal_N"] == pytest.approx(0.0, abs=1e-6)


def test_cad_sim_forwards_prebrake_flag(monkeypatch, tmp_path):
    pytest.importorskip("mujoco")
    from towercatch.rail import hoist_catch

    calls = []
    monkeypatch.setattr(hoist_catch, "run_hoist_catch", lambda *args, **kwargs: calls.append(kwargs) or True)
    assert main(["cad-sim", "--out", str(tmp_path), "--prebrake"]) == 0
    assert calls[0]["prebrake"] is True


@pytest.mark.parametrize("config", [CONFIG, "configs/baseline.yaml"])
def test_toy_arm_dynamics_match_mjcf(config):
    """Small benches must not inherit the old 3.75 kg m² full-size toy inertia."""
    mj = pytest.importorskip("mujoco")
    cfg = load_config(config)
    path = resolve_path(cfg.model.mjcf)
    info = parse_mjcf(path)
    model = mj.MjModel.from_xml_path(str(path))
    plant = ToyPlant(info, cfg)
    for i, side in enumerate(("left", "right")):
        dof = model.joint(f"arm_{side}_hinge").dofadr[0]
        assert plant.J[i] == pytest.approx(model.dof_M0[dof])
        assert plant.b[i] == pytest.approx(model.dof_damping[dof])
    overridden = ToyPlant(info, cfg, arm_inertia=2.0, joint_damping=3.0)
    np.testing.assert_equal(overridden.J, 2.0)
    np.testing.assert_equal(overridden.b, 3.0)
