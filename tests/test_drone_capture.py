"""Exercise the rigid flight assembly, powered approach and unpowered capture."""

import json
from pathlib import Path
import subprocess
import sys

import numpy as np
import pandas as pd
import pytest

from towercatch.rail.drone_catch import (
    APPROACH_DURATION,
    START,
    STATION,
    flatness_feedforward,
    min_snap,
    vee,
)


def test_min_snap_and_rotor_drag_flatness_match_finite_differences():
    np.testing.assert_allclose(min_snap(0.0, 5.0), np.zeros(5), atol=1e-12)
    np.testing.assert_allclose(min_snap(5.0, 5.0), [1.0, 0.0, 0.0, 0.0, 0.0], atol=1e-12)

    delta = STATION - START
    t_eval = 2.3
    eps = 1e-6

    def eval_flat(tau: float):
        prof = min_snap(tau, APPROACH_DURATION)[:, None] * delta
        return flatness_feedforward(prof[1], prof[2], prof[3], prof[4])

    rot0, omega0, domega0 = eval_flat(t_eval)
    rot_p, omega_p, _ = eval_flat(t_eval + eps)
    rot_m, omega_m, _ = eval_flat(t_eval - eps)

    np.testing.assert_allclose(rot0.T @ rot0, np.eye(3), atol=1e-12)
    assert np.linalg.det(rot0) == pytest.approx(1.0, abs=1e-12)

    omega_num = vee(rot0.T @ ((rot_p - rot_m) / (2.0 * eps)))
    domega_num = (omega_p - omega_m) / (2.0 * eps)
    np.testing.assert_allclose(omega0, omega_num, atol=1e-8)
    np.testing.assert_allclose(domega0, domega_num, atol=1e-8)


def test_four_rotors_deliver_rigid_payload_to_both_rails(tmp_path):
    mj = pytest.importorskip("mujoco")
    script = Path(__file__).resolve().parents[1] / "scripts" / "simulate_drone_catch.py"
    subprocess.run([sys.executable, str(script), "--out", str(tmp_path)], check=True)
    result = json.loads((tmp_path / "summary.json").read_text())
    df = pd.read_csv(tmp_path / "trajectory.csv")
    model = mj.MjModel.from_xml_path(str(tmp_path / "catch.xml"))
    drone, booster = model.body("drone"), model.body("booster")
    assert int(drone.parentid[0]) == booster.id and drone.jntnum[0] == 0
    assert booster.subtreemass[0] == pytest.approx(16.0)
    assert result["held"] and not df.ground_contact.any()
    assert (df.hoist_T == 0.0).all()

    rotors = df[[f"rotor_{i}_N" for i in range(1, 5)]]
    assert rotors.min().min() >= 0 and rotors.max().max() < result["rotor_limit_N"]
    np.testing.assert_allclose(rotors.sum(axis=1), df.drone_thrust_N)
    # Flight requires differential thrust to bring the offset payload onto the rails.
    assert (rotors.max(axis=1) - rotors.min(axis=1)).max() > 1.0
    for i in range(1, 5):
        site = model.site(f"rotor_{i}")
        assert int(model.actuator(f"motor_rotor_{i}").trnid[0]) == site.id
        assert np.all(np.abs(site.pos[:2]) >= 0.50)
        assert model.geom(f"disk_{i}").size[0] >= 0.25

    assert df.rocket_x.iloc[0] - df.rocket_x.iloc[-1] > 1.5
    assert df.rocket_z.iloc[0] - df.rocket_z.iloc[-1] > 2.0
    assert list(df.phase.unique()) == [
        "approach",
        "hover",
        "closing",
        "descent",
        "seating",
        "transfer",
        "hold",
    ]
    hover = df[df.phase == "hover"]
    assert result["arm_close_start_s"] - result["hover_stable_since_s"] >= 0.65
    assert (hover.q_l - hover.q_l.iloc[0]).abs().max() < 0.001
    above = df[df.phase.isin(["hover", "closing"])]
    horizontal = above[["rocket_x", "rocket_y"]].to_numpy() - df[["rocket_x", "rocket_y"]].iloc[-1].to_numpy()
    assert np.linalg.norm(horizontal, axis=1).max() < 0.02
    assert (above.rocket_z - df.rocket_z.iloc[-1] - 0.42).abs().max() < 0.001
    descent = df[df.phase == "descent"]
    assert descent.rocket_vz.min() > -0.13
    assert result["first_contact_speed_mps"] < 0.07
    assert result["unpowered_max_tilt_deg"] < 0.1
    assert result["arms_aligned_s"] < result["bilateral_contact_s"] < result["transfer_start_s"]
    assert result["max_flight_xy_error_m"] < 0.02 and result["max_flight_z_error_m"] < 0.001

    hold = df[df.t >= result["hold_window_s"][0]]
    assert (df.loc[df.t >= result["thrust_off_s"], "drone_thrust_N"] == 0.0).all()
    weight = booster.subtreemass[0] * 9.81
    assert hold[["support_l_N", "support_r_N"]].min().min() > weight * 0.4
    assert (hold.support_l_N + hold.support_r_N - weight).abs().max() < weight * 0.02
    for side, sign in (("l", 1), ("r", -1)):
        np.testing.assert_allclose(df[f"rail_{side}_force_y_N"], sign * df[f"support_{side}_N"], atol=1e-12)
    assert result["pin_contact_time_left_s"] == pytest.approx(result["bilateral_contact_s"])
    assert result["pin_contact_time_right_s"] == pytest.approx(result["bilateral_contact_s"])
    assert result["pin_seating_time_diff_ms"] == pytest.approx(0.0)
    assert result["rail_vertical_force_peak_left"] == pytest.approx(result["peak_support_N"][0])
    assert result["rail_vertical_force_peak_right"] == pytest.approx(result["peak_support_N"][1])
    assert result["rocket_max_roll_tilt_deg"] < 0.1
    assert result["final_load_on_rails_fraction"] == pytest.approx(1.0, abs=0.02)
    assert result["rotor_drag_coeff_inv_s"] == pytest.approx(0.18)
    assert result["max_com_xy_error_m"] < 0.001
    assert result["max_com_z_error_m"] < 0.001
