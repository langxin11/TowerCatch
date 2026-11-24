"""双臂控制器：位置闭合、主动导纳与触觉受控滑移，外加安全层。

控制器共用同一接近规划与内环 PD，区别只在接触后的参考位置如何产生：
- position：参考角继续闭合到 q_final，夹持力 ≈ kp·(q - q_final)/L，由位置误差间接产生。
- admittance：接触后冻结参考角，按 m·δ'' + b·δ' + k·δ = F_meas - F_des 生成退让/追踪位移 δ，
  参考角 = q_contact + δ/L。k=0 时相当于对力误差做积分，稳态无静差。
  δ>0 表示张开（退让），因此测得力过大时臂会退让，过小时继续闭合。
- controlled_slip：以剩余滑移预算和切向载荷调节制动力，停止下滑后闩锁为静态夹持。

局限：接触丢失后不会重新进入接近阶段，只会被 delta_max 限幅（见 metrics 的 contact_lost_s）。
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .config import ControllerCfg
from .plant import Obs
from .filters import OneEuroFilter


@dataclass
class ControlOut:
    tau: np.ndarray  # (2,) N·m
    q_ref: np.ndarray  # (2,) rad
    f_des: np.ndarray  # (2,) N（position 控制器为 nan）
    contact: np.ndarray  # (2,) bool，已闩锁接触
    tripped: np.ndarray  # (2,) bool，过力保护已触发
    touch_filtered: np.ndarray | None = None  # (2,) N, feedback signal


class SafetyLayer:
    """力矩限幅、参考角软限位、过力保护（闩锁后按快速速度张开退让）。"""

    def __init__(self, cfg: ControllerCfg):
        self.cfg = cfg
        self.reset()

    def reset(self) -> None:
        self.tripped = np.zeros(2, dtype=bool)
        self._q_retreat = np.zeros(2)

    def filter_ref(self, obs: Obs, q_ref: np.ndarray, dt: float) -> np.ndarray:
        s = self.cfg.safety
        q_ref = np.array(q_ref, dtype=float)
        for i in range(2):
            if not self.tripped[i] and obs.touch[i] > s.force_trip_N:
                self.tripped[i] = True
                self._q_retreat[i] = obs.q[i]
            if self.tripped[i]:
                self._q_retreat[i] = min(
                    self._q_retreat[i] + self.cfg.approach_speed_fast_radps * dt,
                    self.cfg.q_open_rad)
                q_ref[i] = self._q_retreat[i]
        return np.clip(q_ref, s.q_min_rad, s.q_max_rad)

    def filter_tau(self, tau: np.ndarray) -> np.ndarray:
        lim = self.cfg.torque_limit_Nm
        return np.clip(tau, -lim, lim)


class _BaseController:
    def __init__(self, cfg: ControllerCfg):
        self.cfg = cfg
        self.safety = SafetyLayer(cfg)
        self.reset(None)

    def reset(self, obs: Obs | None) -> None:
        c = self.cfg
        q0 = np.full(2, c.q_open_rad) if obs is None else np.array(obs.q, dtype=float)
        self.q_cmd = q0.copy()  # 接近规划的参考角（每侧独立）
        self.safety.reset()
        self.force_filter = OneEuroFilter(c.force_filter)

    def _advance_approach(self, t: float, dt: float, i: int) -> None:
        c = self.cfg
        if t < c.start_delay_s:
            return
        speed = (c.approach_speed_slow_radps if self.q_cmd[i] <= c.q_slow_rad
                 else c.approach_speed_fast_radps)
        self.q_cmd[i] = max(self.q_cmd[i] - speed * dt, c.q_final_rad)

    def _pd(self, obs: Obs, q_ref: np.ndarray) -> np.ndarray:
        c = self.cfg
        return c.kp_Nm_per_rad * (q_ref - obs.q) - c.kd_Nms_per_rad * obs.dq


class PositionClosure(_BaseController):
    """A：位置闭合基线——按规划闭合到 q_final，不使用力反馈（过力保护除外）。"""

    def step(self, obs: Obs, dt: float) -> ControlOut:
        filtered = self.force_filter.update(obs.touch, dt)
        for i in range(2):
            self._advance_approach(obs.t, dt, i)
        q_ref = self.safety.filter_ref(obs, self.q_cmd, dt)
        tau = self.safety.filter_tau(self._pd(obs, q_ref))
        return ControlOut(tau, q_ref, np.full(2, np.nan),
                          obs.touch > self.cfg.contact_threshold_N, self.safety.tripped.copy(), filtered)


class AdmittanceController(_BaseController):
    """C：主动导纳——接触后以目标法向力为参考，通过位移型导纳调节臂角。"""

    def reset(self, obs: Obs | None) -> None:
        super().reset(obs)
        self.latched = np.zeros(2, dtype=bool)
        self.t_contact = np.zeros(2)
        self.q_contact = np.zeros(2)
        self.delta = np.zeros(2)
        self.ddelta = np.zeros(2)

    def step(self, obs: Obs, dt: float) -> ControlOut:
        c, a = self.cfg, self.cfg.admittance
        filtered = self.force_filter.update(obs.touch, dt)
        q_ref = np.zeros(2)
        f_des = np.zeros(2)
        for i in range(2):
            f_meas = filtered[i]
            if not self.latched[i]:
                self._advance_approach(obs.t, dt, i)
                if obs.touch[i] > c.contact_threshold_N:
                    self.latched[i] = True
                    self.t_contact[i] = obs.t
                    self.q_contact[i] = obs.q[i]
                    self.delta[i] = 0.0
                    self.ddelta[i] = 0.0
            if self.latched[i]:
                ramp = min(1.0, (obs.t - self.t_contact[i]) / c.force_ramp_s)
                f_des[i] = c.force_target_N * ramp
                acc = (f_meas - f_des[i] - a.damping_Nsm * self.ddelta[i]
                       - a.stiffness_Npm * self.delta[i]) / a.mass_kg
                self.ddelta[i] += acc * dt
                self.delta[i] += self.ddelta[i] * dt
                if abs(self.delta[i]) > a.delta_max_m:  # 限幅并清速度，防积分饱和
                    self.delta[i] = np.sign(self.delta[i]) * a.delta_max_m
                    self.ddelta[i] = 0.0
                q_ref[i] = self.q_contact[i] + self.delta[i] / c.lever_arm_m
            else:
                q_ref[i] = self.q_cmd[i]
        q_ref = self.safety.filter_ref(obs, q_ref, dt)
        tau = self.safety.filter_tau(self._pd(obs, q_ref))
        return ControlOut(tau, q_ref, f_des, self.latched.copy(), self.safety.tripped.copy(), filtered)


class ControlledSlipController(_BaseController):
    """Tactile friction damper with bounded slip followed by a latched holding phase."""

    def reset(self, obs: Obs | None) -> None:
        super().reset(obs)
        self.latched = np.zeros(2, dtype=bool)
        self.t_contact = np.zeros(2)
        self.q_contact = np.zeros(2)
        self.delta = np.zeros(2)
        self.ddelta = np.zeros(2)
        self.t_both: float | None = None
        self.z_contact: float | None = None
        self.arrested = False
        self.v_peak_down = 0.0

    def step(self, obs: Obs, dt: float) -> ControlOut:
        c, a, cs = self.cfg, self.cfg.admittance, self.cfg.controlled_slip
        filtered = self.force_filter.update(obs.touch, dt)
        # Latch both sides before computing references so they share the same phase.
        for i in range(2):
            if not self.latched[i]:
                self._advance_approach(obs.t, dt, i)
                if obs.touch[i] > c.contact_threshold_N:
                    self.latched[i] = True
                    self.t_contact[i] = obs.t
                    self.q_contact[i] = obs.q[i]
                    self.delta[i] = self.ddelta[i] = 0.0
        if self.latched.all() and self.t_both is None:
            self.t_both = obs.t
            self.z_contact = float(obs.rocket_pos[2])

        v_down = max(0.0, float(-obs.rocket_vel[2]))
        slip_z = 0.0
        if self.z_contact is not None:
            self.v_peak_down = max(self.v_peak_down, v_down)
            slip_z = max(0.0, self.z_contact - float(obs.rocket_pos[2]))
            # A near-zero initial velocity must not bypass the braking phase.
            if not self.arrested and (
                (v_down <= cs.arrest_vel_thr_mps
                 and (obs.t - self.t_both >= 0.03 or self.v_peak_down > 2.0 * cs.arrest_vel_thr_mps))
                or slip_z >= cs.slip_budget_m
            ):
                self.arrested = True

        q_ref = self.q_cmd.copy()
        f_des = np.zeros(2)
        for i in range(2):
            if not self.latched[i]:
                continue
            f_meas = filtered[i]
            ramp = min(1.0, (obs.t - self.t_contact[i]) / c.force_ramp_s)
            if self.z_contact is None:
                f_des[i] = c.force_target_N * ramp
            elif self.arrested:
                # Budget exhaustion latches holding, but descent still needs braking.
                if v_down > cs.arrest_vel_thr_mps:
                    w_est = max(
                        float(obs.ft.sum()),
                        2.0 * cs.mu_assumed * c.force_target_N / cs.hold_safety_factor,
                    )
                    a_emerg = 0.5 * v_down**2 / 0.004
                    n_emerg = (w_est / 9.81 * a_emerg
                               + cs.braking_gain_Ns_per_m * v_down) / (2.0 * cs.mu_assumed)
                else:
                    n_emerg = 0.0
                f_lock = c.force_target_N + n_emerg
                f_des[i] = float(np.clip(f_lock * ramp, cs.f_min_N, c.safety.force_trip_N * 0.85))
            else:
                d_rem = max(cs.slip_budget_m - slip_z, 0.004)
                a_des = 0.5 * v_down**2 / d_rem
                w_est = max(float(obs.ft.sum()),
                            2.0 * cs.mu_assumed * c.force_target_N / cs.hold_safety_factor)
                m_est = w_est / 9.81
                eta_i = float(obs.ft[i]) / max(cs.mu_assumed * max(float(f_meas), 1.0), 1e-3)
                n_brake = ((m_est * a_des + cs.braking_gain_Ns_per_m * v_down) / (2.0 * cs.mu_assumed)
                           + cs.tangential_gain_N * max(0.0, eta_i - cs.tangential_ratio_target))
                base_hold = c.force_target_N * 0.55
                f_raw = max(cs.f_min_N, base_hold + n_brake)
                f_des[i] = float(np.clip(f_raw * ramp, cs.f_min_N if ramp > 0.5 else 0.0,
                                         c.safety.force_trip_N * 0.85))
            acc = (f_meas - f_des[i] - a.damping_Nsm * self.ddelta[i]
                   - a.stiffness_Npm * self.delta[i]) / a.mass_kg
            self.ddelta[i] += acc * dt
            self.delta[i] += self.ddelta[i] * dt
            if abs(self.delta[i]) > a.delta_max_m:
                self.delta[i] = np.sign(self.delta[i]) * a.delta_max_m
                self.ddelta[i] = 0.0
            q_ref[i] = self.q_contact[i] + self.delta[i] / c.lever_arm_m
        q_ref = self.safety.filter_ref(obs, q_ref, dt)
        tau = self.safety.filter_tau(self._pd(obs, q_ref))
        return ControlOut(tau, q_ref, f_des, self.latched.copy(), self.safety.tripped.copy(), filtered)


def make_controller(cfg: ControllerCfg) -> _BaseController:
    if cfg.type == "position":
        return PositionClosure(cfg)
    if cfg.type == "admittance":
        return AdmittanceController(cfg)
    if cfg.type == "controlled_slip":
        return ControlledSlipController(cfg)
    raise ValueError(f"未知控制器类型 {cfg.type!r}")
