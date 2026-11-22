"""Pytest suite verifying MuJoCo 4.0 6-DOF free-body dual-pin contact catch."""

from __future__ import annotations

import numpy as np
import pytest

from towercatch.fullscale.catch import load_catch_trajectory


@pytest.mark.fullscale
@pytest.mark.solver
@pytest.mark.slow
def test_mujoco_4_6dof_contact_catch_under_3d_wind_gusts(fullscale_catch_run):
    """Verify closed-loop MuJoCo 4.0 6-DOF catch with real dual-pin rail contact and damped settling."""
    _, _, _, mj, _ = fullscale_catch_run

    assert mj["caught"], f"Booster failed to settle cleanly on rails: {mj}"
    assert mj["latched"]
    assert not mj["hull_scrape"], "Booster hull scraped chopstick inner rail!"
    assert mj["render_status"] == "disabled"
    assert 0.40 <= mj["max_rail_left_stroke_m"] <= 0.95
    assert 0.40 <= mj["max_rail_right_stroke_m"] <= 0.95
    assert 1.0 <= mj["peak_overload_g"] <= 2.2
    assert mj["final_tilt_deg"] < 2.5
    assert mj["final_speed_m_s"] < 0.25


@pytest.mark.fullscale
@pytest.mark.solver
def test_catch_trajectory_roundtrip_without_pickle(fullscale_catch_run):
    """Verify persisted 50 Hz catch telemetry reloads identically."""
    _, _, _, mj, run_dir = fullscale_catch_run
    reloaded = load_catch_trajectory(run_dir)
    assert len(reloaded) == len(mj["history"])
    np.testing.assert_allclose(reloaded[-1]["r_pin"], mj["history"][-1]["r_pin"])
    np.testing.assert_allclose(reloaded[0]["T_B"], mj["history"][0]["T_B"])
    assert reloaded[-1]["latched"] == mj["history"][-1]["latched"]
