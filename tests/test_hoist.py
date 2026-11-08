import numpy as np
import pytest

from towercatch.config import HoistCfg
from towercatch.hoist import Hoist, smoothstep
from towercatch.plant import Obs

W = 117.72


def _obs(t, f):
    return Obs(t=t, q=np.zeros(2), dq=np.zeros(2), touch=np.array([f, f], float))


def _tensions(cfg, f_touch_after=100.0, t_contact=1.0, t_end=4.0, dt=0.002):
    h = Hoist(cfg, W)
    out = []
    for k in range(int(t_end / dt)):
        t = k * dt
        out.append((t, h.tension(_obs(t, f_touch_after if t >= t_contact else 0.0))))
    return out, h


def test_smoothstep_endpoints_and_monotonic():
    xs = np.linspace(-1, 2, 50)
    ys = [smoothstep(x) for x in xs]
    assert ys[0] == 0.0 and ys[-1] == 1.0
    assert all(b >= a for a, b in zip(ys, ys[1:]))


def test_full_tension_before_ready_and_zero_after_full_transfer():
    cfg = HoistCfg(transfer_fraction=1.0, ready_hold_s=0.2, transfer_time_s=1.0)
    ts, h = _tensions(cfg)
    assert all(T == pytest.approx(W) for t, T in ts if t < 1.2)  # 触发前保持全重
    assert ts[-1][1] == pytest.approx(0.0, abs=1e-9)
    assert h.t_transfer_start == pytest.approx(1.2, abs=0.01)
    assert all(b[1] <= a[1] + 1e-12 for a, b in zip(ts, ts[1:]))  # 单调不增


def test_partial_transfer_leaves_residual_tension():
    ts, _ = _tensions(HoistCfg(transfer_fraction=0.4))
    assert ts[-1][1] == pytest.approx(0.6 * W)


def test_zero_fraction_never_unloads_hoist():
    ts, _ = _tensions(HoistCfg(transfer_fraction=0.0))
    assert all(T == pytest.approx(W) for _, T in ts)


def test_below_ready_force_never_triggers():
    ts, h = _tensions(HoistCfg(transfer_fraction=1.0, ready_force_N=40.0), f_touch_after=30.0)
    assert h.t_transfer_start is None and ts[-1][1] == pytest.approx(W)


def test_ready_timer_resets_if_contact_flickers():
    h = Hoist(HoistCfg(transfer_fraction=1.0, ready_hold_s=0.2), W)
    for t, f in ((0.0, 100), (0.1, 100), (0.15, 0), (0.3, 100), (0.4, 100)):
        h.tension(_obs(t, f))
    assert h.t_transfer_start is None  # 0.15 处中断，0.3 起重新计时，0.4 时尚未满 0.2 s


def test_disabled_hoist_applies_no_force():
    assert Hoist(HoistCfg(enabled=False), W).tension(_obs(0.0, 0.0)) == 0.0
