import numpy as np
import pytest

from towercatch.config import load_config
from towercatch.controllers import (
    AdmittanceController, ControlledSlipController, PositionClosure, make_controller,
)
from towercatch.mjcf_info import parse_mjcf
from towercatch.config import resolve_path
from towercatch.plant import Obs
from towercatch.toy import ToyPlant


def _obs(t=0.0, q=(0.35, 0.35), dq=(0.0, 0.0), touch=(0.0, 0.0)):
    return Obs(t=t, q=np.array(q, float), dq=np.array(dq, float), touch=np.array(touch, float))


def _closed_loop(overrides=(), duration=5.0):
    cfg = load_config("configs/baseline.yaml", list(overrides))
    info = parse_mjcf(resolve_path(cfg.model.mjcf))
    plant = ToyPlant(info, cfg)
    ctl = make_controller(cfg.controller)
    obs = plant.reset()
    ctl.reset(obs)
    log = []
    for _ in range(int(duration / plant.dt)):
        out = ctl.step(obs, plant.dt)
        log.append((obs.t, obs.touch.copy(), out))
        obs = plant.step(out.tau, plant.weight_N)
    return log


def test_factory_returns_expected_types(cfg):
    assert isinstance(make_controller(cfg.controller), AdmittanceController)
    cfg2 = load_config("configs/baseline.yaml", ["controller.type=position"])
    assert isinstance(make_controller(cfg2.controller), PositionClosure)


def test_approach_is_monotonic_then_slows_down(cfg):
    ctl = make_controller(cfg.controller)
    dt, prev, speeds, refs = 0.002, 0.35, [], []
    for k in range(1500):
        out = ctl.step(_obs(t=k * dt), dt)
        speeds.append((prev - out.q_ref[0]) / dt)
        refs.append(out.q_ref[0])
        assert out.q_ref[0] <= prev + 1e-12
        prev = out.q_ref[0]
    c = cfg.controller
    assert speeds[10] == pytest.approx(0.0, abs=1e-9)  # start_delay 内不动
    assert max(speeds) == pytest.approx(c.approach_speed_fast_radps, rel=0.02)
    in_slow_zone = [s for s, q in zip(speeds, refs) if -0.04 < q < c.q_slow_rad - 0.01]
    assert in_slow_zone and all(s == pytest.approx(c.approach_speed_slow_radps, rel=0.02)
                                for s in in_slow_zone)
    assert refs[-1] == pytest.approx(c.q_final_rad)  # 最终停在 q_final


def test_torque_is_always_clipped_to_limit(cfg):
    ctl = make_controller(cfg.controller)
    out = ctl.step(_obs(t=1.0, q=(0.35, -0.15)), 0.002)  # 巨大位置误差
    assert np.all(np.abs(out.tau) <= cfg.controller.torque_limit_Nm + 1e-12)


def test_reference_is_clipped_to_soft_limits():
    cfg = load_config("configs/baseline.yaml", ["controller.q_final_rad=-0.15"])
    ctl = make_controller(cfg.controller)
    out = None
    for k in range(6000):
        out = ctl.step(_obs(t=k * 0.002, q=(0.0, 0.0)), 0.002)
    assert np.all(out.q_ref >= cfg.controller.safety.q_min_rad - 1e-12)


def test_overforce_trips_and_retreats(cfg):
    ctl = make_controller(cfg.controller)
    out = ctl.step(_obs(t=1.0, q=(0.0, 0.0), touch=(cfg.controller.safety.force_trip_N + 1, 0.0)), 0.002)
    assert out.tripped.tolist() == [True, False]
    ref0 = out.q_ref[0]
    out = ctl.step(_obs(t=1.002, q=(0.0, 0.0), touch=(0.0, 0.0)), 0.002)  # 力消失后仍闩锁
    assert out.tripped[0] and out.q_ref[0] > ref0


def test_admittance_latches_on_contact_and_freezes_reference(cfg):
    ctl = make_controller(cfg.controller)
    ctl.step(_obs(t=1.0, q=(0.02, 0.02)), 0.002)
    out = ctl.step(_obs(t=1.002, q=(0.02, 0.02), touch=(5.0, 0.0)), 0.002)
    assert out.contact.tolist() == [True, False]
    assert ctl.q_contact[0] == pytest.approx(0.02)
    # 接触瞬间 F_des=0、测得力>0 -> 应向"张开"方向退让（参考角不减小）
    assert out.q_ref[0] >= 0.02 - 1e-9


def test_admittance_converges_to_target_force_on_toy():
    log = _closed_loop()
    f_end = log[-1][1]
    assert f_end[0] == pytest.approx(60.0, rel=0.02)
    assert f_end[1] == pytest.approx(60.0, rel=0.02)


def test_position_closure_force_is_set_by_position_error():
    log = _closed_loop(["controller.type=position"])
    f_end = log[-1][1][0]
    expected = 2000.0 * (-0.0046 - (-0.05)) / 1.08  # kp * (q_touch - q_final) / L
    assert f_end == pytest.approx(expected, rel=0.05)


def test_admittance_force_error_has_no_steady_state_offset_for_other_targets():
    for target in (30.0, 90.0):
        log = _closed_loop([f"controller.force_target_N={target}"], duration=5.0)
        assert log[-1][1][0] == pytest.approx(target, rel=0.02)


def test_offset_rocket_is_eventually_clamped_on_both_sides():
    log = _closed_loop(["scenario.rocket_offset_m=[0,0.02,0]"], duration=6.0)
    f = log[-1][1]
    assert f[0] > 20.0 and f[1] > 20.0
    t_l = next(t for t, touch, _ in log if touch[0] > 1.0)
    t_r = next(t for t, touch, _ in log if touch[1] > 1.0)
    assert t_l < t_r  # 偏向左侧：左臂先接触


def _slip_controller():
    cfg = load_config("configs/baseline.yaml", ["controller.type=controlled_slip"])
    ctl = make_controller(cfg.controller)
    assert isinstance(ctl, ControlledSlipController)
    return ctl


def _slip_obs(t=1.0, z=1.0, vz=-0.1, touch=(10.0, 10.0), q=(0.02, 0.03)):
    obs = _obs(t=t, q=q, touch=touch)
    obs.rocket_pos = np.array([0.0, 0.0, z])
    obs.rocket_vel = np.array([0.0, 0.0, vz])
    return obs


def test_controlled_slip_bilateral_latch_waits_for_second_side_and_resets():
    ctl = _slip_controller()
    first = ctl.step(_slip_obs(touch=(10.0, 0.0)), 0.002)
    assert first.contact.tolist() == [True, False]
    assert ctl.t_both is None and ctl.z_contact is None
    second = ctl.step(_slip_obs(t=1.02, z=0.998, touch=(0.0, 10.0), q=(0.01, 0.015)), 0.002)
    assert second.contact.tolist() == [True, True]
    assert ctl.t_both == pytest.approx(1.02)
    assert ctl.z_contact == pytest.approx(0.998)
    np.testing.assert_allclose(ctl.q_contact, [0.02, 0.015])
    lost = ctl.step(_slip_obs(t=1.022, touch=(0.0, 0.0)), 0.002)
    assert lost.contact.all()
    assert ctl.t_both == pytest.approx(1.02)
    ctl.step(_slip_obs(t=1.024, vz=0.0), 0.002)
    assert ctl.arrested

    ctl.reset(_slip_obs(t=0.0, touch=(0.0, 0.0)))
    assert ctl.t_both is None and ctl.z_contact is None
    assert not ctl.arrested and ctl.v_peak_down == 0.0
    np.testing.assert_array_equal(ctl.delta, np.zeros(2))
    np.testing.assert_array_equal(ctl.ddelta, np.zeros(2))
    assert not ctl.step(_slip_obs(t=0.002, touch=(0.0, 0.0)), 0.002).contact.any()


def test_controlled_slip_near_zero_initial_speed_waits_before_arrest():
    ctl = _slip_controller()
    for k in range(15):
        ctl.step(_slip_obs(t=1.0 + k * 0.002, vz=-0.001), 0.002)
        assert not ctl.arrested
    # Use a sample strictly beyond 30 ms to avoid binary rounding at the boundary.
    ctl.step(_slip_obs(t=1.032, vz=-0.001), 0.002)
    assert ctl.arrested


def test_controlled_slip_prior_descent_allows_early_arrest_and_stays_locked():
    ctl = _slip_controller()
    ctl.step(_slip_obs(vz=-0.1), 0.002)
    assert not ctl.arrested
    ctl.step(_slip_obs(t=1.002, vz=0.0), 0.002)
    assert ctl.arrested
    ctl.step(_slip_obs(t=1.004, vz=-0.1), 0.002)
    assert ctl.arrested


def test_controlled_slip_exhausted_budget_forces_lock_while_still_descending():
    ctl = _slip_controller()
    ctl.step(_slip_obs(vz=-0.1), 0.002)
    budget = ctl.cfg.controlled_slip.slip_budget_m
    ctl.step(_slip_obs(t=1.002, z=1.0 - budget + 0.001, vz=-0.1), 0.002)
    assert not ctl.arrested
    ctl.step(_slip_obs(t=1.004, z=1.0 - budget - 1e-6, vz=-0.1), 0.002)
    assert ctl.arrested
    ctl.step(_slip_obs(t=1.006, z=1.0, vz=-0.1), 0.002)
    assert ctl.arrested


def test_controlled_slip_exhausted_budget_retains_emergency_braking():
    ctl = _slip_controller()
    ctl.step(_slip_obs(vz=-0.5), 0.002)
    budget = ctl.cfg.controlled_slip.slip_budget_m
    # Let the force ramp finish before comparing the two braking references.
    braking = ctl.step(_slip_obs(t=2.0, z=1.0 - budget + 0.001, vz=-0.5), 0.002)
    assert not ctl.arrested
    locked = ctl.step(_slip_obs(t=2.002, z=1.0 - budget - 1e-6, vz=-0.5), 0.002)
    assert ctl.arrested
    assert np.all(locked.f_des > ctl.cfg.force_target_N)
    assert np.all(locked.f_des >= braking.f_des)
    stopped = ctl.step(_slip_obs(t=2.004, z=1.0 - budget, vz=0.0), 0.002)
    np.testing.assert_allclose(stopped.f_des, ctl.cfg.force_target_N)
