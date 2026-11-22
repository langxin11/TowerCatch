import numpy as np
import pandas as pd
import pytest

from towercatch.metrics import COLUMNS, SummaryContext, summarize, tilt_deg

DT = 0.002
CTX = SummaryContext(weight_N=117.72, mu_eff=0.8, torque_limit_Nm=120.0, contact_threshold_N=1.0,
                     slip_tolerance_m=0.005, transfer_fraction=1.0)


def _frame(n=1000, **cols):
    df = pd.DataFrame(0.0, index=range(n), columns=COLUMNS)
    df["t"] = np.arange(n) * DT
    df["rocket_qw"] = 1.0
    df["rocket_z"] = 1.35
    df["hoist_T"] = CTX.weight_N
    for k, v in cols.items():
        df[k] = v
    return df


def test_first_contact_and_time_difference():
    tl = np.zeros(1000)
    tl[300:] = 50.0
    tr = np.zeros(1000)
    tr[350:] = 50.0
    s = summarize(_frame(touch_l=tl, touch_r=tr), CTX)
    assert s["first_contact_left_s"] == pytest.approx(0.6)
    assert s["first_contact_right_s"] == pytest.approx(0.7)
    assert s["contact_time_diff_s"] == pytest.approx(0.1)
    assert s["both_contact_s"] == pytest.approx(0.7)


def test_peaks_rise_rate_and_force_difference_rms():
    tl = np.zeros(1000)
    tl[300:] = 50.0
    tr = np.zeros(1000)
    tr[300:] = 40.0
    s = summarize(_frame(touch_l=tl, touch_r=tr), CTX)
    assert s["peak_touch_left_N"] == 50.0 and s["peak_touch_total_N"] == 90.0
    assert s["force_diff_rms_N"] == pytest.approx(10.0)
    # 阶跃的上升率 = 阶跃幅值 / 实际窗口（dt=2 ms 时 round(5 ms/dt)=2 步 = 4 ms）
    assert s["force_rise_window_s"] == pytest.approx(0.004)
    assert s["peak_force_rise_rate_Nps"] == pytest.approx(50.0 / s["force_rise_window_s"], rel=0.01)


def test_slip_is_measured_from_both_contact_time_and_flags_ground():
    f = np.full(1000, 60.0)
    z = np.full(1000, 1.35)
    z[500:] = np.linspace(1.35, 1.0, 500)
    vz = np.zeros(1000)
    vz[500:] = -0.3
    ground = np.zeros(1000)
    ground[-1] = 1.0
    s = summarize(_frame(touch_l=f, touch_r=f, rocket_z=z, rocket_vz=vz, ground_contact=ground,
                         fn_l=f, fn_r=f, ft_l=f, ft_r=f), CTX)
    assert s["slip_max_m"] == pytest.approx(0.35)
    assert s["slip_speed_max_mps"] == pytest.approx(0.3)
    assert s["ground_contact"] is True and s["held_at_end"] is False
    assert s["friction_utilization_max"] == pytest.approx(1.0 / 0.8)


def test_held_requires_contact_small_slip_no_ground_no_trip():
    f = np.full(1000, 60.0)
    assert summarize(_frame(touch_l=f, touch_r=f), CTX)["held_at_end"] is True
    tripped = np.zeros(1000)
    tripped[10] = 1.0
    assert summarize(_frame(touch_l=f, touch_r=f, tripped_l=tripped), CTX)["held_at_end"] is False
    assert summarize(_frame(), CTX)["held_at_end"] is False  # 从未接触


def test_never_contacted_yields_none_not_crash():
    s = summarize(_frame(), CTX)
    assert s["first_contact_left_s"] is None and s["slip_max_m"] is None


def test_contact_lost_time_and_torque_saturation():
    tl = np.full(1000, 60.0)
    tl[500:600] = 0.0
    tau = np.zeros(1000)
    tau[:100] = -120.0
    s = summarize(_frame(touch_l=tl, touch_r=np.full(1000, 60.0), tau_l=tau), CTX)
    assert s["contact_lost_s"] == pytest.approx(100 * DT)
    assert s["torque_saturation_fraction"] == pytest.approx(100 / 2000)
    assert s["motor_peak_torque_Nm"] == 120.0


def test_tilt_from_quaternion():
    assert tilt_deg(np.array([1.0]), np.array([0.0]), np.array([0.0]), np.array([0.0]))[0] == 0.0
    a = np.radians(10) / 2
    t = tilt_deg(np.array([np.cos(a)]), np.array([np.sin(a)]), np.array([0.0]), np.array([0.0]))[0]
    assert t == pytest.approx(10.0, abs=1e-6)


def test_load_transfer_actual():
    T = np.full(1000, CTX.weight_N)
    T[500:] = 0.0
    s = summarize(_frame(hoist_T=T, touch_l=np.full(1000, 60.0), touch_r=np.full(1000, 60.0)), CTX)
    assert s["load_transfer_actual"] == pytest.approx(1.0)
    assert s["load_transfer_start_s"] == pytest.approx(1.0)


def test_creeping_rocket_is_not_reported_as_held_even_if_total_slip_is_small():
    f = np.full(1000, 60.0)
    z = np.full(1000, 1.35)
    z[900:] = 1.35 - 0.0005 * np.arange(100) * 0.1  # 总下滑 < 5 mm
    vz = np.full(1000, -0.01)  # 但仍以 10 mm/s 向下蠕滑
    s = summarize(_frame(touch_l=f, touch_r=f, rocket_z=z, rocket_vz=vz), CTX)
    assert s["slip_final_m"] < CTX.slip_tolerance_m
    assert s["slip_speed_final_mps"] == pytest.approx(0.01)
    assert s["held_at_end"] is False


def test_arrest_metric_ignores_transient_stop_before_final_settling():
    touch = np.zeros(100)
    touch[10:] = 60.0
    vz = np.full(100, -0.1)
    vz[25:35] = 0.0
    vz[65:] = -0.001
    summary = summarize(_frame(n=100, touch_l=touch, touch_r=touch, rocket_vz=vz), CTX)
    assert summary["arrest_time_after_contact_s"] == pytest.approx((65 - 10) * DT)


@pytest.mark.parametrize("final_vz", [-0.1, 0.1])
def test_arrest_metric_requires_entire_suffix_to_remain_slow(final_vz):
    vz = np.zeros(100)
    vz[-1] = final_vz
    summary = summarize(_frame(n=100, touch_l=60.0, touch_r=60.0, rocket_vz=vz), CTX)
    assert summary["arrest_time_after_contact_s"] is None


@pytest.mark.parametrize("left_touch", [0.0, 60.0])
def test_no_bilateral_contact_has_no_arrest_or_dissipation_metric(left_touch):
    summary = summarize(_frame(n=100, touch_l=left_touch, rocket_vz=-0.1, ft_l=20.0), CTX)
    assert summary["arrest_time_after_contact_s"] is None
    assert summary["slip_energy_dissipated_J"] is None


def test_slip_energy_counts_only_downward_motion_after_bilateral_contact():
    touch = [0.0, 0.0, 60.0, 60.0, 60.0, 60.0, 60.0]
    summary = summarize(_frame(
        n=7, touch_l=touch, touch_r=touch, ft_l=5.0, ft_r=7.0,
        rocket_vz=[-0.8, -0.8, -0.2, 0.1, 0.0, -0.05, 0.0]), CTX)
    assert summary["slip_energy_dissipated_J"] == pytest.approx(12.0 * (0.2 + 0.05) * DT)
