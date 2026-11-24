"""记录时间序列并按 docs/legacy_shell_clamp/workflow_and_control.md 的"建议记录指标"生成摘要。

滑移用竖直方向衡量：pad 只绕竖直轴转动，没有竖直运动，所以火箭相对 pad 的竖向滑移 = 火箭 z 的变化。
参考时刻取"两侧都已接触"的时刻 t_both。
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import pandas as pd

from .controllers import ControlOut
from .plant import Obs

COLUMNS = [
    "t", "q_l", "q_r", "dq_l", "dq_r", "qref_l", "qref_r", "tau_l", "tau_r",
    "touch_l", "touch_r", "fdes_l", "fdes_r", "fn_l", "fn_r", "ft_l", "ft_r", "hoist_T",
    "rocket_x", "rocket_y", "rocket_z", "rocket_vx", "rocket_vy", "rocket_vz",
    "rocket_qw", "rocket_qx", "rocket_qy", "rocket_qz", "rocket_wx", "rocket_wy", "rocket_wz",
    "ground_contact", "tripped_l", "tripped_r", "latched_l", "latched_r",
    "touch_filtered_l", "touch_filtered_r",
]


class Recorder:
    def __init__(self) -> None:
        self.rows: list[list[float]] = []

    def append(self, obs: Obs, out: ControlOut, hoist_T: float) -> None:
        self.rows.append([
            obs.t, *obs.q, *obs.dq, *out.q_ref, *out.tau, *obs.touch, *out.f_des, *obs.fn, *obs.ft,
            hoist_T, *obs.rocket_pos, *obs.rocket_vel, *obs.rocket_quat, *obs.rocket_angvel,
            float(obs.ground_contact), *out.tripped.astype(float), *out.contact.astype(float),
            *(obs.touch if out.touch_filtered is None else out.touch_filtered),
        ])

    def to_frame(self) -> pd.DataFrame:
        return pd.DataFrame(self.rows, columns=COLUMNS)


@dataclass
class SummaryContext:
    weight_N: float
    mu_eff: float
    torque_limit_Nm: float
    contact_threshold_N: float
    slip_tolerance_m: float
    transfer_fraction: float
    creep_tolerance_mps: float = 0.002


def _first_time(t: np.ndarray, mask: np.ndarray) -> float | None:
    return float(t[np.argmax(mask)]) if mask.any() else None


def _f(x) -> float | None:
    return None if x is None or not np.isfinite(x) else float(x)


def tilt_deg(qw, qx, qy, qz) -> np.ndarray:
    """火箭轴线（体系 z）与世界竖直方向的夹角。"""
    zz = 1.0 - 2.0 * (qx**2 + qy**2)
    return np.degrees(np.arccos(np.clip(zz, -1.0, 1.0)))


def summarize(df: pd.DataFrame, ctx: SummaryContext) -> dict:
    t = df["t"].to_numpy()
    dt = float(np.median(np.diff(t))) if len(t) > 1 else 0.0
    thr = ctx.contact_threshold_N
    tl, tr = df["touch_l"].to_numpy(), df["touch_r"].to_numpy()

    t_l, t_r = _first_time(t, tl > thr), _first_time(t, tr > thr)
    t_both = max(t_l, t_r) if (t_l is not None and t_r is not None) else None
    out: dict = {
        "first_contact_left_s": _f(t_l), "first_contact_right_s": _f(t_r),
        "contact_time_diff_s": _f(abs(t_l - t_r)) if t_both is not None else None,
        "both_contact_s": _f(t_both),
        "peak_touch_left_N": float(tl.max()), "peak_touch_right_N": float(tr.max()),
        "peak_touch_total_N": float((tl + tr).max()),
    }

    # 力上升率：5 ms 窗口内的最大增量速率
    n = max(1, int(round(0.005 / dt))) if dt > 0 else 1
    rise = 0.0
    if len(t) > n:
        for f in (tl, tr):
            rise = max(rise, float(np.max((f[n:] - f[:-n]) / (n * dt))))
    out["peak_force_rise_rate_Nps"] = rise
    out["force_rise_window_s"] = n * dt  # 实际窗口 = round(5 ms/dt) 个步长

    z, y, x = df["rocket_z"].to_numpy(), df["rocket_y"].to_numpy(), df["rocket_x"].to_numpy()
    out["rocket_lateral_disp_max_m"] = float(np.max(np.hypot(x - x[0], y - y[0])))
    out["rocket_tilt_max_deg"] = float(tilt_deg(df["rocket_qw"], df["rocket_qx"],
                                                df["rocket_qy"], df["rocket_qz"]).max())
    out["rocket_angvel_max_radps"] = float(np.linalg.norm(
        df[["rocket_wx", "rocket_wy", "rocket_wz"]].to_numpy(), axis=1).max())

    # 力差 RMS 与滑移（均从 t_both 之后统计）
    if t_both is not None:
        after = t >= t_both
        both = after & (tl > thr) & (tr > thr)
        out["force_diff_rms_N"] = _f(np.sqrt(np.mean((tl[both] - tr[both]) ** 2))) if both.any() else None
        z_ref = z[np.argmax(after)]
        slip = z_ref - z[after]
        out["slip_max_m"] = float(slip.max())
        out["slip_final_m"] = float(slip[-1])
        out["slip_speed_max_mps"] = float(max(0.0, -df["rocket_vz"].to_numpy()[after].min()))
        tail = max(1, int(round(0.1 / dt))) if dt > 0 else 1  # 末 0.1 s 平均下滑速度：识别仍在蠕滑
        out["slip_speed_final_mps"] = float(max(0.0, -np.mean(df["rocket_vz"].to_numpy()[-tail:])))
        fn_sum = df["fn_l"].to_numpy() + df["fn_r"].to_numpy()
        ft_sum = df["ft_l"].to_numpy() + df["ft_r"].to_numpy()
        vz = df["rocket_vz"].to_numpy()[after]
        # 1D axial work integral: (ft_l + ft_r) * max(0, -vz) * dt.
        # Exact for 1D vertical slip; approximate with lateral or torsional motion.
        out["slip_energy_dissipated_J"] = float(np.sum(ft_sum[after] * np.maximum(0.0, -vz)) * dt)
        # Suffix all-test: a transient pause followed by renewed slip is not an arrest.
        slow = np.abs(vz) <= max(ctx.creep_tolerance_mps * 4.0, 0.008)
        settled = np.logical_and.accumulate(slow[::-1])[::-1]
        out["arrest_time_after_contact_s"] = _first_time(t[after] - t_both, settled)
        valid = after & (fn_sum > 2 * thr)
        out["friction_utilization_max"] = (
            _f(np.max(ft_sum[valid] / (ctx.mu_eff * fn_sum[valid]))) if valid.any() else None)
    else:
        out.update(force_diff_rms_N=None, slip_max_m=None, slip_final_m=None,
                   slip_speed_max_mps=None, slip_speed_final_mps=None,
                   friction_utilization_max=None, slip_energy_dissipated_J=None,
                   arrest_time_after_contact_s=None)

    # 触点丢失：首次接触后 touch 低于阈值的累计时间（取两侧较大者）
    lost = 0.0
    for f, t0 in ((tl, t_l), (tr, t_r)):
        if t0 is not None and dt > 0:
            lost = max(lost, float(np.sum((t >= t0) & (f < thr)) * dt))
    out["contact_lost_s"] = lost

    # 驱动
    tau = df[["tau_l", "tau_r"]].to_numpy()
    out["motor_peak_torque_Nm"] = float(np.abs(tau).max())
    out["torque_saturation_fraction"] = float(np.mean(np.abs(tau) >= 0.999 * ctx.torque_limit_Nm))
    dq = df[["dq_l", "dq_r"]].to_numpy()
    out["control_effort_N2m2s"] = float(np.sum(tau**2) * dt)
    out["mech_work_J"] = float(np.sum(np.abs(tau * dq)) * dt)

    # 吊载
    T = df["hoist_T"].to_numpy()
    out["hoist_tension_final_N"] = float(T[-1])
    out["hoist_tension_min_N"] = float(T.min())
    out["load_transfer_actual"] = float(1.0 - T[-1] / ctx.weight_N) if ctx.weight_N > 0 else None
    out["load_transfer_start_s"] = _first_time(t, T < ctx.weight_N - 1e-6)

    # 标志位
    out["ground_contact"] = bool(df["ground_contact"].any())
    trip = (df["tripped_l"] > 0) | (df["tripped_r"] > 0)
    out["force_trip"] = bool(trip.any())
    out["force_trip_time_s"] = _first_time(t, trip.to_numpy())
    held = (t_both is not None and (tl[-1] > thr and tr[-1] > thr)
            and out["slip_final_m"] is not None and out["slip_final_m"] <= ctx.slip_tolerance_m
            and out["slip_speed_final_mps"] <= ctx.creep_tolerance_mps
            and not out["ground_contact"] and not out["force_trip"])
    out["held_at_end"] = bool(held)
    out["note_held"] = ("held_at_end 要求：两侧仍接触、末端下滑≤容差且无持续蠕滑、未触地、未触发过力保护。"
                        "transfer_fraction=0 时吊绳承担全部重量，它不能说明抱臂具备承载能力。")
    return out
