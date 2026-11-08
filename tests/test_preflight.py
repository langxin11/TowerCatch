from towercatch.config import load_config
from towercatch.preflight import FAIL, WARN, format_report, has_failures, run_preflight


def _status(checks, fragment):
    return [c.status for c in checks if fragment in c.name]


def test_baseline_has_no_failures_or_warnings(cfg):
    checks = run_preflight(cfg)
    assert not has_failures(checks)
    assert not [c for c in checks if c.status == WARN], format_report(checks)


def test_penetrating_model_fails(cfg, tmp_path):
    """回归：把根部 y 改回原脚手架的 0.17 必须被 preflight 拦下。"""
    from towercatch.config import resolve_path
    text = resolve_path(cfg.model.mjcf).read_text(encoding="utf-8")
    assert 'pos="0.18 0.183 1.0"' in text and 'pos="0.18 -0.183 1.0"' in text
    bad = text.replace('pos="0.18 0.183 1.0"', 'pos="0.18 0.17 1.0"').replace(
        'pos="0.18 -0.183 1.0"', 'pos="0.18 -0.17 1.0"')
    p = tmp_path / "bad.xml"
    p.write_text(bad, encoding="utf-8")
    cfg2 = load_config("configs/baseline.yaml", [f"model.mjcf={p}"])
    checks = run_preflight(cfg2)
    assert FAIL in _status(checks, "初始穿透")


def test_broken_sign_convention_fails(cfg, tmp_path):
    from towercatch.config import resolve_path
    text = resolve_path(cfg.model.mjcf).read_text(encoding="utf-8")
    bad = text.replace('name="arm_right_hinge" type="hinge" axis="0 0 -1"',
                       'name="arm_right_hinge" type="hinge" axis="0 0 1"')
    assert bad != text
    p = tmp_path / "bad_sign.xml"
    p.write_text(bad, encoding="utf-8")
    checks = run_preflight(load_config("configs/baseline.yaml", [f"model.mjcf={p}"]))
    assert FAIL in _status(checks, "q>0 为张开")


def test_full_load_transfer_with_weak_force_warns(cfg):
    cfg2 = load_config("configs/baseline.yaml", ["hoist.transfer_fraction=1.0"])
    checks = run_preflight(cfg2)
    assert WARN in _status(checks, "配置的载荷转移比例")
    assert WARN in _status(checks, "火箭底部离地")


def test_full_load_transfer_beyond_motor_capability_fails():
    cfg = load_config("configs/baseline.yaml", [
        "hoist.transfer_fraction=1.0", "controller.force_target_N=110", "preflight.safety_factor=2.0"])
    assert FAIL in _status(run_preflight(cfg), "配置的载荷转移比例")


def test_unreachable_target_force_is_caught():
    """回归：delta_max 过小使导纳目标力不可达，吊绳卸载永远不会触发。"""
    cfg = load_config("configs/baseline.yaml", [
        "controller.admittance.delta_max_m=0.05", "controller.kp_Nm_per_rad=800",
        "hoist.transfer_fraction=0.5"])
    checks = run_preflight(cfg)
    assert FAIL in _status(checks, "目标力可达")
    assert FAIL in _status(checks, "吊绳卸载能否触发")


def test_closing_command_must_pass_contact_angle():
    cfg = load_config("configs/baseline.yaml", ["controller.q_final_rad=0.0"])
    assert FAIL in _status(run_preflight(cfg), "闭合指令越过接触角")


def test_torque_limit_above_actuator_range_fails():
    cfg = load_config("configs/baseline.yaml", ["controller.torque_limit_Nm=200"])
    assert FAIL in _status(run_preflight(cfg), "力矩限幅")
