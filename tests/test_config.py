from dataclasses import fields

import pytest

from towercatch.config import ControlledSlipCfg, ConfigError, apply_overrides, load_config, parse_override


def test_baseline_loads():
    cfg = load_config("configs/baseline.yaml")
    assert cfg.controller.type == "admittance"
    assert cfg.hoist.transfer_fraction == 0.0


def test_overrides_apply_and_coerce():
    cfg = load_config("configs/baseline.yaml", [
        "controller.type=position", "contact.mu=0.5", "contact.solref=[0.02, 1]",
        "model.timestep_s=1e-3", "scenario.rocket_offset_m=[0, 0.02, 0]"])
    assert cfg.controller.type == "position"
    assert cfg.contact.mu == 0.5
    assert cfg.contact.solref == [0.02, 1.0]
    assert cfg.model.timestep_s == 1e-3
    assert cfg.scenario.rocket_offset_m == [0.0, 0.02, 0.0]


def test_unknown_key_is_rejected():
    with pytest.raises(ConfigError, match="未知配置项"):
        load_config("configs/baseline.yaml", ["controller.kpp=1"])


def test_out_of_range_values_are_rejected():
    with pytest.raises(ConfigError):
        load_config("configs/baseline.yaml", ["hoist.transfer_fraction=1.5"])
    with pytest.raises(ConfigError):
        load_config("configs/baseline.yaml", ["controller.type=foo"])
    with pytest.raises(ConfigError):
        load_config("configs/baseline.yaml", ["scenario.rocket_offset_m=[0, 1]"])


def test_wrong_type_is_rejected():
    with pytest.raises(ConfigError):
        load_config("configs/baseline.yaml", ["controller.kp_Nm_per_rad=abc"])


def test_parse_override_and_nested_creation():
    assert parse_override("a.b=1e-3") == (["a", "b"], 1e-3)
    assert apply_overrides({}, ["x.y.z=2"]) == {"x": {"y": {"z": 2}}}
    with pytest.raises(ConfigError):
        parse_override("no_equals_sign")


@pytest.mark.parametrize("name", [field.name for field in fields(ControlledSlipCfg)])
@pytest.mark.parametrize("value", [".nan", ".inf", "-.inf"])
def test_controlled_slip_rejects_nonfinite_parameters(name, value):
    with pytest.raises(ConfigError, match=name):
        load_config("configs/baseline.yaml", [f"controller.controlled_slip.{name}={value}"])


@pytest.mark.parametrize("name,value", [
    ("slip_budget_m", 0), ("slip_budget_m", -0.01),
    ("arrest_vel_thr_mps", 0), ("arrest_vel_thr_mps", -0.01),
    ("mu_assumed", 0), ("mu_assumed", -0.1),
    ("hold_safety_factor", 0.999),
    ("tangential_ratio_target", 0), ("tangential_ratio_target", -0.1),
    ("tangential_ratio_target", 1.001),
    ("braking_gain_Ns_per_m", -0.01), ("tangential_gain_N", -0.01), ("f_min_N", -0.01),
])
def test_controlled_slip_rejects_out_of_domain_parameters(name, value):
    with pytest.raises(ConfigError, match=name):
        load_config("configs/baseline.yaml", [f"controller.controlled_slip.{name}={value}"])


def test_controlled_slip_accepts_domain_boundaries():
    cfg = load_config("configs/baseline.yaml", [
        "controller.type=controlled_slip",
        "controller.controlled_slip.slip_budget_m=0.001",
        "controller.controlled_slip.arrest_vel_thr_mps=0.001",
        "controller.controlled_slip.mu_assumed=0.001",
        "controller.controlled_slip.hold_safety_factor=1",
        "controller.controlled_slip.tangential_ratio_target=1",
        "controller.controlled_slip.braking_gain_Ns_per_m=0",
        "controller.controlled_slip.tangential_gain_N=0",
        "controller.controlled_slip.f_min_N=0",
    ])
    assert cfg.controller.type == "controlled_slip"
    assert cfg.controller.controlled_slip.hold_safety_factor == 1.0
    assert cfg.controller.controlled_slip.f_min_N == 0.0
