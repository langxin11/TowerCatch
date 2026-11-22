"""Verify SOCP approach constraints, spline derivatives, and capture integration."""

import json

import numpy as np
import pytest

from towercatch.cli import main
from towercatch.flight import ConvexApproachParams, flatness_feedforward, plan_convex_approach, vee
from towercatch.rail.drone_catch import APPROACH_DURATION, START, STATION, run_drone_catch


def _assert_dense_diagnostics(traj):
    params = traj.params
    times = np.linspace(0.0, params.duration_s, (params.num_knots - 1) * 10 + 1)
    states = np.asarray([traj.eval(float(t)) for t in times])
    pos, vel, acc = (states[:, order] for order in range(3))
    xi = acc + np.array([0.0, 0.0, params.gravity_mps2]) + params.drag_coeff_inv_s * vel
    xi_norm = np.linalg.norm(xi, axis=1)
    # Project velocity along the thrust direction, as in the physical rotor model.
    thrust_direction = xi / xi_norm[:, None]
    thrust = params.mass_kg * (
        xi_norm - params.drag_coeff_inv_s * np.einsum("ij,ij->i", thrust_direction, vel)
    )
    tilt = np.degrees(np.arctan2(np.linalg.norm(xi[:, :2], axis=1), xi[:, 2]))
    summary = json.loads(json.dumps(traj.summary_dict(), allow_nan=False))
    expected = {
        "min_x_m": np.min(pos[:, 0]),
        "min_z_m": np.min(pos[:, 2]),
        "max_tilt_deg": np.max(tilt),
        "peak_thrust_N": np.max(thrust),
    }
    for name, value in expected.items():
        assert getattr(traj, name) == pytest.approx(value, rel=0, abs=1e-10)
        assert summary[name] == pytest.approx(value, rel=0, abs=1e-10)
    return pos, xi, thrust


@pytest.mark.solver
def test_convex_approach_splines_and_flatness_match_finite_differences():
    pytest.importorskip("cvxpy")
    pytest.importorskip("clarabel")
    traj = plan_convex_approach(START, STATION)
    for t, position in ((0.0, START), (APPROACH_DURATION, STATION)):
        state = traj.eval(t)
        np.testing.assert_allclose(state[0], position, rtol=0, atol=1e-9)
        np.testing.assert_allclose(state[1:], np.zeros((4, 3)), rtol=0, atol=1e-9)

    # Outside the planning horizon, preserve endpoint states and return independent arrays.
    for t, idx in ((-1.0, 0), (APPROACH_DURATION + 1.0, -1)):
        for actual, knots in zip(traj.eval(t), (traj.pos, traj.vel, traj.acc, traj.jerk, traj.snap)):
            np.testing.assert_array_equal(actual, knots[idx])
            assert not np.shares_memory(actual, knots)

    eps = 1e-6
    for t in 0.5 * (traj.t_knots[:-1] + traj.t_knots[1:]):
        state = traj.eval(float(t))
        state_p = traj.eval(float(t + eps))
        state_m = traj.eval(float(t - eps))
        for order in range(4):
            numerical = (state_p[order] - state_m[order]) / (2.0 * eps)
            np.testing.assert_allclose(state[order + 1], numerical, rtol=0, atol=1e-7)

        rot, omega, domega = flatness_feedforward(*state[1:])
        rot_p, omega_p, _ = flatness_feedforward(*state_p[1:])
        rot_m, omega_m, _ = flatness_feedforward(*state_m[1:])
        np.testing.assert_allclose(rot.T @ rot, np.eye(3), rtol=0, atol=1e-12)
        assert np.linalg.det(rot) == pytest.approx(1.0, abs=1e-12)
        omega_num = vee(rot.T @ ((rot_p - rot_m) / (2.0 * eps)))
        domega_num = (omega_p - omega_m) / (2.0 * eps)
        np.testing.assert_allclose(omega, omega_num, rtol=0, atol=1e-7)
        np.testing.assert_allclose(domega, domega_num, rtol=0, atol=1e-7)

    # The integrated polynomial must meet the next optimized knot in all five states.
    for k, t in enumerate(traj.t_knots[1:], 1):
        left_state = traj.eval(float(np.nextafter(t, -np.inf)))
        for actual, knots in zip(left_state, (traj.pos, traj.vel, traj.acc, traj.jerk, traj.snap)):
            np.testing.assert_allclose(actual, knots[k], rtol=0, atol=1e-8)


@pytest.mark.solver
def test_convex_approach_enforces_keepout_and_tilt_under_adverse_velocity():
    pytest.importorskip("cvxpy")
    pytest.importorskip("clarabel")
    start_vel = np.array([-1.5, -0.35, -0.5])
    params = ConvexApproachParams(max_tilt_deg=7.5, keepout_x_m=1.22)
    traj = plan_convex_approach(START, STATION, params, start_vel=start_vel)
    assert traj.solver_status == "optimal"
    np.testing.assert_allclose(traj.eval(0.0)[1], start_vel, rtol=0, atol=1e-9)
    assert traj.min_x_m >= 1.22 - 1e-6
    assert traj.max_tilt_deg <= 7.5 + 1e-3
    thrust_limit = params.thrust_margin * 4 * params.max_rotor_thrust_N
    assert traj.peak_thrust_N <= thrust_limit + 1e-3

    gravity = np.array([0.0, 0.0, params.gravity_mps2])
    xi_knots = traj.acc + gravity + params.drag_coeff_inv_s * traj.vel
    drag_speed = params.drag_coeff_inv_s * np.linalg.norm(traj.vel, axis=1)
    assert np.min(xi_knots[:, 2] - drag_speed) >= params.min_thrust_fraction * params.gravity_mps2 - 1e-5
    assert np.max(np.linalg.norm(xi_knots, axis=1) + drag_speed) <= thrust_limit / params.mass_kg + 1e-5
    assert traj.min_z_m >= STATION[2] - params.min_altitude_margin_m - 1e-5
    corridor_radius = params.corridor_radius_min_m + params.corridor_glide_tan * (
        traj.pos[:, 2] - STATION[2] + params.min_altitude_margin_m
    )
    assert np.all(np.linalg.norm(traj.pos[:, :2] - STATION[:2], axis=1) <= corridor_radius + 1e-5)
    dense_pos, dense_xi, dense_thrust = _assert_dense_diagnostics(traj)
    assert np.min(dense_pos[:, 0]) >= 1.22 - 1e-6
    assert np.max(dense_thrust) <= thrust_limit + 1e-3
    assert np.all(
        np.linalg.norm(dense_xi[:, :2], axis=1)
        <= np.tan(np.radians(params.max_tilt_deg)) * dense_xi[:, 2] + 1e-4
    )

    summary = json.loads(json.dumps(traj.summary_dict(), allow_nan=False))
    assert summary["solver_status"] in ("optimal", "optimal_inaccurate")
    assert summary["num_knots"] == 61
    assert summary["thrust_limit_N"] == pytest.approx(thrust_limit)
    assert summary["min_x_m"] == pytest.approx(np.min(dense_pos[:, 0]))


@pytest.mark.solver
def test_convex_approach_bounds_physical_thrust_during_steep_descent():
    pytest.importorskip("cvxpy")
    pytest.importorskip("clarabel")
    params = ConvexApproachParams(duration_s=8.0)
    start_vel = np.array([0.0, 0.0, -6.0])
    traj = plan_convex_approach(
        STATION + np.array([0.0, 0.0, 20.0]), STATION, params, start_vel=start_vel,
    )
    assert traj.solver_status == "optimal"
    np.testing.assert_allclose(traj.eval(0.0)[1], start_vel, rtol=0, atol=1e-9)
    _, _, dense_thrust = _assert_dense_diagnostics(traj)
    thrust_limit = params.thrust_margin * 4 * params.max_rotor_thrust_N
    assert np.max(dense_thrust) <= thrust_limit + 1e-3


@pytest.mark.solver
def test_drone_catch_with_convex_planner_and_cli(tmp_path, capsys):
    pytest.importorskip("cvxpy")
    pytest.importorskip("clarabel")
    held = run_drone_catch(tmp_path, planner="convex")
    assert held is True
    summary = json.loads((tmp_path / "summary.json").read_text(encoding="utf-8"))
    assert summary["held"] is True
    assert summary["trajectory_profile"] == "convex_socp_approach"
    assert summary["planner_mode"] == "convex"
    assert summary["convex_guidance"]["min_x_m"] >= 1.18 - 1e-5
    capsys.readouterr()
    with pytest.raises(SystemExit) as exc:
        main(["drone-sim", "--help"])
    assert exc.value.code == 0
    help_text = capsys.readouterr().out
    assert "--planner" in help_text
    assert "--max-tilt-deg" in help_text
    assert "--keepout-x" in help_text
