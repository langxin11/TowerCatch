"""MJCF 几何 / 符号约定 / 摩擦承载公式。其中几个测试是对原始脚手架缺陷的回归保护。"""

import math
from dataclasses import replace

import pytest

from towercatch import physics as ph
from towercatch.mjcf_info import LEFT, RIGHT


def _center(info):
    return ph.rocket_center_xy(info), info.rocket_radius


def test_no_initial_penetration_at_parallel_pose(info):
    c, r = _center(info)
    for arm in info.arms.values():
        gap, _ = ph.pad_gap(arm, 0.0, c, r)
        assert gap == pytest.approx(0.005, abs=1e-6)  # 每侧 5 mm 间隙


def test_regression_original_scaffold_penetrated(info):
    """原脚手架 root_y=0.17 时 pad 内表面距中心线 0.117 m < 火箭半径 0.125 m。"""
    c, r = _center(info)
    bad = replace(info.arms[LEFT], root=(0.18, 0.17, 1.0))
    gap, _ = ph.pad_gap(bad, 0.0, c, r)
    assert gap == pytest.approx(-0.008, abs=1e-6)


def test_positive_q_opens_both_arms(info):
    c, r = _center(info)
    for arm in info.arms.values():
        gaps = [ph.pad_gap(arm, q, c, r)[0] for q in (-0.05, 0.0, 0.05, 0.2, 0.35)]
        assert gaps == sorted(gaps) and gaps[0] < gaps[-1]


def test_left_right_mirror_symmetry(info):
    c, r = _center(info)
    for q in (-0.1, 0.0, 0.2, 0.35):
        gl = ph.pad_gap(info.arms[LEFT], q, c, r)[0]
        gr = ph.pad_gap(info.arms[RIGHT], q, c, r)[0]
        assert gl == pytest.approx(gr, abs=1e-12)


def test_touch_angle_is_zero_gap_and_inside_joint_range(info):
    c, r = _center(info)
    for arm in info.arms.values():
        q = ph.touch_angle(arm, c, r)
        assert q is not None and arm.q_range[0] < q < 0.0
        assert abs(ph.pad_gap(arm, q, c, r)[0]) < 1e-9


def test_contact_point_is_well_inside_pad(info):
    c, r = _center(info)
    for arm in info.arms.values():
        q = ph.touch_angle(arm, c, r)
        _, foot = ph.pad_gap(arm, q, c, r)
        x0, x1 = arm.pad_pos[0] - arm.pad_half[0], arm.pad_pos[0] + arm.pad_half[0]
        assert min(foot - x0, x1 - foot) > 0.1  # 原脚手架仅 0.08 m 且在远端


def test_open_keyframe_matches_controller_q_open_and_is_clear(info, cfg):
    key = info.keyframes["open"]
    assert key[0] == key[1] == pytest.approx(cfg.controller.q_open_rad)
    assert len(key) == 9  # 2 个铰链 + 自由关节 7
    c, r = _center(info)
    assert min(ph.pad_gap(a, key[0], c, r)[0] for a in info.arms.values()) > 0.1


def test_friction_formulas():
    w, mu = 117.72, 0.8
    n = ph.required_normal_force(w, mu, fraction=1.0, safety_factor=1.0)
    assert n == pytest.approx(w / (2 * mu))
    assert ph.friction_capacity(n, mu) == pytest.approx(w)
    assert ph.max_transfer_fraction(n, mu, w, 1.0) == pytest.approx(1.0)
    assert ph.max_transfer_fraction(n, mu, w, 1.5) == pytest.approx(1.0 / 1.5)
    with pytest.raises(ValueError):
        ph.required_normal_force(w, 0.0)


def test_baseline_torque_margin_matches_hand_calculation(info, cfg):
    c, r = _center(info)
    arm = info.arms[LEFT]
    lever = ph.contact_lever(arm, ph.touch_angle(arm, c, r), c)
    assert lever == pytest.approx(1.08, abs=0.005)
    n_max = ph.max_normal_force_from_torque(120.0, lever)
    safety = ph.friction_capacity(n_max, 0.8) / info.rocket_weight
    assert math.isclose(safety, 1.51, abs_tol=0.01)
