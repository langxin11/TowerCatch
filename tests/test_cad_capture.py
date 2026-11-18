"""Exercise the reproducible CAD collision demo without graphics or CAD exports."""
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
import pandas as pd
import pytest


def test_cad_feet_support_booster_after_hoist_transfer(tmp_path):
    mj = pytest.importorskip("mujoco")
    script = Path(__file__).resolve().parents[1] / "scripts" / "simulate_cad_catch.py"
    subprocess.run([sys.executable, str(script), "--out", str(tmp_path)], check=True)
    result = json.loads((tmp_path / "summary.json").read_text(encoding="utf-8"))
    trajectory = pd.read_csv(tmp_path / "trajectory.csv")

    assert result["held"] and not trajectory.ground_contact.any()
    free_approach = trajectory[trajectory.t < 1]
    assert (free_approach[["support_l_N", "support_r_N"]] == 0).all().all()
    assert free_approach.rocket_z.iloc[-1] < free_approach.rocket_z.iloc[0] - 0.15
    assert result["bilateral_contact_s"] < result["transfer_start_s"]
    hold = trajectory[trajectory.t >= 4]
    assert (hold.hoist_T == 0).all()
    assert (hold[["support_l_N", "support_r_N"]] > 45).all().all()
    assert (hold.support_l_N + hold.support_r_N - 12 * 9.81).abs().max() < 1
    assert hold.rocket_z.max() - hold.rocket_z.min() < 0.001
    assert result["pin_contact_time_left_s"] == pytest.approx(result["bilateral_contact_s"])
    assert result["pin_contact_time_right_s"] == pytest.approx(result["bilateral_contact_s"])
    assert result["pin_seating_time_diff_ms"] == pytest.approx(0.0)
    assert result["rail_vertical_force_peak_left"] == pytest.approx(result["peak_support_N"][0])
    assert result["rail_vertical_force_peak_right"] == pytest.approx(result["peak_support_N"][1])
    assert result["rocket_max_roll_tilt_deg"] < 0.1
    assert result["final_load_on_rails_fraction"] == pytest.approx(1.0, abs=0.02)

    model = mj.MjModel.from_xml_path(str(tmp_path / "catch.xml"))
    data = mj.MjData(model)
    data.qpos[:2] = 0.35
    mj.mj_forward(model, data)
    for side, short, sign in (("left", "l", 1), ("right", "r", -1)):
        site = model.site(f"rail_frame_{side}")
        # The frame follows the top of each seat as the hinges turn in opposite directions.
        rotation = data.site_xmat[site.id].reshape(3, 3)
        np.testing.assert_allclose(rotation[:, 0], [np.cos(0.35), sign * np.sin(0.35), 0], atol=1e-12)
        np.testing.assert_allclose(rotation[:, 1], [0, 0, sign], atol=1e-12)
        np.testing.assert_allclose(rotation[:, 2], [np.sin(0.35), -sign * np.cos(0.35), 0], atol=1e-12)
        np.testing.assert_allclose(np.cross(rotation[:, 0], rotation[:, 1]), rotation[:, 2], atol=1e-12)
        seat = model.geom(f"seat_{side}")
        np.testing.assert_allclose(data.site_xpos[site.id] - data.geom_xpos[seat.id], [0, 0, seat.size[2]],
                                   atol=1e-12)
        np.testing.assert_allclose(trajectory[f"rail_{short}_force_y_N"],
                                   sign * trajectory[f"support_{short}_N"], atol=1e-12)
        # In this centred run both feet land on the horizontal seats.
        for axis in "xz":
            np.testing.assert_allclose(trajectory[f"rail_{short}_friction_{axis}_N"],
                                       trajectory[f"rail_{short}_force_{axis}_N"], atol=1e-7)


def test_ramp_normal_has_along_rail_component_without_friction():
    mj = pytest.importorskip("mujoco")
    from towercatch.rail.hoist_catch import contact_loads

    # A 15° frictionless ramp and a left arm yawed 30° about world Z.
    # A vertical load on the foot has a contact reaction along the ramp normal.
    model = mj.MjModel.from_xml_string("""
        <mujoco><worldbody>
          <geom name="ramp" type="plane" size="1 1 .1" euler="0 15 0" condim="1"/>
          <body euler="0 0 30"><site name="rail" xyaxes="1 0 0 0 0 1"/></body>
          <body pos="0 0 .049"><freejoint/>
            <geom name="foot" type="sphere" size=".05" condim="1"/>
          </body>
        </worldbody></mujoco>""")
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    vertical, force, friction, _ = contact_loads(
        model, data, [model.geom("foot").id], [{model.geom("ramp").id}], [model.site("rail").id], -1)
    assert vertical[0] > 0
    ratio = np.tan(np.deg2rad(15))
    np.testing.assert_allclose(force[0] / vertical[0],
                               [ratio * np.cos(np.pi / 6), 1, ratio * np.sin(np.pi / 6)])
    np.testing.assert_allclose(friction[0], 0, atol=1e-12)


def test_rail_geometry_matches_cad_source(monkeypatch):
    cad_dir = Path(__file__).resolve().parents[1] / "cad"
    monkeypatch.syspath_prepend(str(cad_dir))
    import catch_geometry as cad_src
    from towercatch.rail import geometry as rail_geom

    for attr in (
        "SHELL_RADIUS",
        "RAIL_TOP_Z",
        "RAIL_HALF_WIDTH",
        "HINGE_X",
        "HINGE_OFFSET_Y",
        "BOOSTER_X",
        "OPEN_ANGLE_RAD",
        "TOWER_HEIGHT",
        "HINGE_Z",
        "CATCH_FOOT_RADIUS",
        "CATCH_FOOT_BOTTOM_Z",
        "RAIL_CENTER_X",
        "RAIL_FLAT_LENGTH",
        "SEATED_BOOSTER_Z",
    ):
        assert getattr(rail_geom, attr) == getattr(cad_src, attr)
