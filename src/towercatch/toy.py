"""玩具被控对象：两个一自由度臂 + 一维横向火箭 + 竖直库仑摩擦。

仅用于在没有 MuJoCo 的环境里调试控制逻辑与数据流水线（CI、笔记本、教学），
不具备物理保真度：小角度线性化、点接触弹簧阻尼、无切向耦合，结果不能当作仿真结论。
几何参数从 MJCF 读取，符号约定与 MuJoCo 模型一致（q>0 张开）。
"""

from __future__ import annotations

import math

import numpy as np

from . import physics as ph
from .config import Config
from .mjcf_info import LEFT, MjcfInfo
from .plant import Obs
from .preflight import effective_mu


class ToyPlant:
    kind = "toy"

    def __init__(self, info: MjcfInfo, cfg: Config, substeps: int = 4,
                 contact_stiffness: float = 1.0e5, contact_damping: float = 800.0,
                 arm_inertia: float | None = None, joint_damping: float | None = None):
        self.dt = cfg.model.timestep_s or info.timestep
        self.sub = substeps
        self.K, self.C = contact_stiffness, contact_damping
        arms = list(info.arms.values())
        self.J = (np.array([arm.hinge_inertia_kgm2 for arm in arms])
                  if arm_inertia is None else arm_inertia)
        self.b = (np.array([arm.hinge_damping_Nms for arm in arms])
                  if joint_damping is None else joint_damping)
        self.R = info.rocket_radius
        self.m = info.rocket_mass
        self.g = info.gravity
        self.weight_N = info.rocket_weight
        self.mu_eff = effective_mu(info, cfg)
        center = ph.rocket_center_xy(info)
        arm = info.arms[LEFT]
        self.L = ph.contact_lever(arm, 0.0, center)
        self.d0 = ph.pad_gap(arm, 0.0, center, self.R)[0] + self.R  # q=0 时 pad 面到中心线距离
        self.q_lo, self.q_hi = arm.q_range
        self.tau_lim = (arm.ctrl_range[1] if arm.ctrl_range else 120.0)
        self._pos0 = np.array(info.rocket_pos, dtype=float) + np.array(cfg.scenario.rocket_offset_m)
        self._vel0 = np.array(cfg.scenario.rocket_init_vel_mps, dtype=float)
        self._floor_z = info.ground_z + info.rocket_half_height  # 火箭质心的最低高度（世界系）
        key = info.keyframes.get(cfg.model.keyframe)
        self._q0 = np.array(key[:2]) if key else np.zeros(2)
        self.reset()

    # ------------------------------------------------------------------
    def reset(self) -> Obs:
        self.t = 0.0
        self.q = self._q0.copy()
        self.dq = np.zeros(2)
        self.y, self.vy = float(self._pos0[1]), float(self._vel0[1])
        self.z, self.vz = float(self._pos0[2]), float(self._vel0[2])
        self.F = np.zeros(2)
        self.ft = np.zeros(2)
        return self._obs()

    def _obs(self) -> Obs:
        return Obs(
            t=self.t, q=self.q.copy(), dq=self.dq.copy(), touch=self.F.copy(),
            fn=self.F.copy(), ft=self.ft.copy(),
            rocket_pos=np.array([self._pos0[0], self.y, self.z]),
            rocket_vel=np.array([0.0, self.vy, self.vz]),
            ground_contact=bool(self.z <= self._floor_z + 1e-9))

    # ------------------------------------------------------------------
    def step(self, tau: np.ndarray, hoist_force_N: float) -> Obs:
        h = self.dt / self.sub
        tau = np.clip(np.asarray(tau, dtype=float), -self.tau_lim, self.tau_lim)
        for _ in range(self.sub):
            yl = self.d0 + self.L * self.q[0]
            yr_ = -(self.d0 + self.L * self.q[1])
            pl = (self.y + self.R) - yl
            pr = yr_ - (self.y - self.R)
            dpl = self.vy - self.L * self.dq[0]
            dpr = -self.L * self.dq[1] - self.vy
            fl = max(0.0, self.K * pl + self.C * dpl) if pl > 0 else 0.0
            fr = max(0.0, self.K * pr + self.C * dpr) if pr > 0 else 0.0
            self.F = np.array([fl, fr])
            # 横向与关节
            self.vy += (-fl + fr) / self.m * h
            acc = (tau + self.F * self.L - self.b * self.dq) / self.J
            self.dq = self.dq + acc * h
            self.q = self.q + self.dq * h
            for i in range(2):  # 关节限位
                if self.q[i] < self.q_lo or self.q[i] > self.q_hi:
                    self.q[i] = min(max(self.q[i], self.q_lo), self.q_hi)
                    self.dq[i] = 0.0
            self.y += self.vy * h
            self._vertical(hoist_force_N, fl + fr, h)
        self.t += self.dt
        return self._obs()

    def _vertical(self, tension: float, n_sum: float, h: float) -> None:
        f_ext = tension - self.m * self.g
        fc = self.mu_eff * n_sum
        floor = self._floor_z
        at_floor = self.z <= floor + 1e-9
        if at_floor and f_ext < 0.0 and self.vz <= 0.0:
            self.z, self.vz, self.ft = floor, 0.0, np.zeros(2)
            return
        if abs(self.vz) < 1e-4 and abs(f_ext) <= fc:
            self.vz = 0.0
            self.ft = np.full(2, abs(f_ext) / 2.0)
            return
        s = math.copysign(1.0, self.vz if abs(self.vz) > 1e-6 else f_ext)
        vz_new = self.vz + (f_ext - s * fc) / self.m * h
        if self.vz * vz_new < 0.0 and abs(f_ext) <= fc:
            vz_new = 0.0
        self.vz = vz_new
        self.ft = np.full(2, fc / 2.0)
        self.z += self.vz * h
        if self.z < floor:
            self.z, self.vz = floor, max(self.vz, 0.0)
