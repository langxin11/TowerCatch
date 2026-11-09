import numpy as np
import pytest
from towercatch.config import ForceFilterCfg, ConfigError, config_from_dict, load_config
from towercatch.filters import OneEuroFilter
from towercatch.controllers import make_controller
from towercatch.plant import Obs
from towercatch.metrics import Recorder


def test_exact_exponential_and_previous_filtered_derivative():
    cfg = ForceFilterCfg(enabled=True, median3=False, beta=0, min_cutoff_hz=2)
    f = OneEuroFilter(cfg)
    assert f.update(np.array([0.0, 7.0]), 0.01).tolist() == [0.0, 7.0]
    alpha = -np.expm1(-2 * np.pi * 2 * 0.01)
    first = f.update(np.array([10.0, 7.0]), 0.01)
    assert first[0] == pytest.approx(10 * alpha)
    prev_d = f.derivative.copy()
    f.update(np.array([10.0, 7.0]), 0.01)
    ad = -np.expm1(-2 * np.pi * 10 * 0.01)
    assert f.derivative[0] == pytest.approx(prev_d[0] + ad * ((10 - first[0]) / 0.01 - prev_d[0]))
    assert f.value[1] == 7


def test_median_rejects_spike_and_cutoff_is_bounded():
    f = OneEuroFilter(ForceFilterCfg(enabled=True))
    for x in [0, 0, 1000, 0]:
        assert f.update(np.array([x, 0.0]), 0.002)[0] == 0
    for _ in range(3):
        f.update(np.array([1000.0, 0.0]), 0.002)
    assert f.cutoff_hz.tolist() == [60.0, 8.0]
    f.reset()
    assert f.update(np.array([5.0, 9.0]), 0.002).tolist() == [5.0, 9.0]


@pytest.mark.parametrize("dt", [0, -1, float("nan")])
def test_invalid_dt(dt):
    with pytest.raises(ValueError):
        OneEuroFilter(ForceFilterCfg()).update(np.zeros(2), dt)


@pytest.mark.parametrize(
    "values", [{"beta": -1}, {"min_cutoff_hz": 0}, {"max_cutoff_hz": 1}, {"beta": float("nan")}]
)
def test_invalid_filter_config(values):
    with pytest.raises(ConfigError):
        config_from_dict({"controller": {"force_filter": values}})


def test_raw_safety_contact_and_logging_survive_filtered_spike():
    cfg = load_config()
    ctl = make_controller(cfg.controller)

    def obs(t, force):
        return Obs(t, np.zeros(2), np.zeros(2), np.array([force, 0.0]))

    ctl.step(obs(0, 0), 0.002)
    raw = obs(0.002, 300)
    out = ctl.step(raw, 0.002)
    assert out.touch_filtered[0] == 0
    assert out.tripped[0] and out.contact[0]
    rec = Recorder()
    rec.append(raw, out, 0)
    df = rec.to_frame()
    assert df.touch_l.iloc[0] == 300 and df.touch_filtered_l.iloc[0] == 0
    ctl.reset(None)
    assert ctl.step(obs(0, 7), 0.002).touch_filtered[0] == 7


def test_disabled_is_exact_passthrough():
    f = OneEuroFilter(ForceFilterCfg(enabled=False))
    for force in [0, 5, 100, 0]:
        assert f.update(np.array([force, 1.0]), 0.002).tolist() == [force, 1.0]
