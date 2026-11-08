"""MuJoCo 被控对象。

注意：本模块的 MuJoCo 调用没有在作者的沙箱里运行过（沙箱无法安装 mujoco）。
首次使用请先运行 `uv run pytest tests/test_mujoco_smoke.py`，它会检查符号约定、初始无接触和传感器读数。
"""

from __future__ import annotations

import math

import numpy as np

from .config import Config, resolve_path
from .mjcf_info import (
    ARM_JOINTS, GROUND_GEOM, LEFT, MOTORS, PAD_GEOMS, RIGHT, ROCKET_BODY, ROCKET_GEOM,
)
from .plant import Obs

SIDES = (LEFT, RIGHT)  # 索引 0 = 左，1 = 右


class MujocoPlant:
    kind = "mujoco"

    def __init__(self, cfg: Config):
        import mujoco  # 延迟导入：没装 mujoco 的环境仍可跑 preflight / toy

        self.mj = mujoco
        self.cfg = cfg
        path = resolve_path(cfg.model.mjcf)
        self.model = mujoco.MjModel.from_xml_path(str(path))
        if cfg.model.timestep_s is not None:
            self.model.opt.timestep = cfg.model.timestep_s
        self.data = mujoco.MjData(self.model)
        self.dt = float(self.model.opt.timestep)

        obj = mujoco.mjtObj
        self._aid = [self._id(obj.mjOBJ_ACTUATOR, MOTORS[s]) for s in SIDES]
        self._rocket_bid = self._id(obj.mjOBJ_BODY, ROCKET_BODY)
        self._rocket_jid = self._id(obj.mjOBJ_JOINT, "rocket_free")
        self._rocket_gid = self._id(obj.mjOBJ_GEOM, ROCKET_GEOM)
        self._ground_gid = self._id(obj.mjOBJ_GEOM, GROUND_GEOM)
        self._pad_gids = [self._id(obj.mjOBJ_GEOM, PAD_GEOMS[s]) for s in SIDES]
        for s in SIDES:  # 关节存在性检查
            self._id(obj.mjOBJ_JOINT, ARM_JOINTS[s])
        self._sens_cache: dict[str, tuple[int, int]] = {}
        for name in ("touch_left", "touch_right", "q_left", "q_right", "dq_left", "dq_right",
                     "rocket_pos", "rocket_quat", "rocket_linvel", "rocket_angvel"):
            sid = self._id(obj.mjOBJ_SENSOR, name)
            self._sens_cache[name] = (int(self.model.sensor_adr[sid]), int(self.model.sensor_dim[sid]))

        self._apply_contact_overrides()
        g = float(np.linalg.norm(self.model.opt.gravity))
        self.weight_N = float(self.model.body_mass[self._rocket_bid]) * g
        self.mu_eff = max(float(self.model.geom_friction[self._rocket_gid, 0]),
                          *(float(self.model.geom_friction[g_, 0]) for g_ in self._pad_gids))

    # ------------------------------------------------------------------
    def _id(self, objtype, name: str) -> int:
        i = self.mj.mj_name2id(self.model, objtype, name)
        if i < 0:
            raise RuntimeError(f"MJCF 中找不到 {objtype.name} {name!r}；检查 mjcf_info.py 里的名字约定")
        return int(i)

    def _apply_contact_overrides(self) -> None:
        c = self.cfg.contact
        for gid in (*self._pad_gids, self._rocket_gid):
            if c.mu is not None:
                self.model.geom_friction[gid, 0] = c.mu
            if c.solref is not None:
                self.model.geom_solref[gid, :] = c.solref
            if c.solimp is not None:
                self.model.geom_solimp[gid, :] = c.solimp

    def _sens(self, name: str) -> np.ndarray:
        adr, dim = self._sens_cache[name]
        return np.array(self.data.sensordata[adr:adr + dim], dtype=float)

    # ------------------------------------------------------------------
    def reset(self) -> Obs:
        mj, m, d = self.mj, self.model, self.data
        mj.mj_resetData(m, d)
        kid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_KEY, self.cfg.model.keyframe)
        if kid >= 0:
            mj.mj_resetDataKeyframe(m, d, kid)
        qadr = int(m.jnt_qposadr[self._rocket_jid])
        dadr = int(m.jnt_dofadr[self._rocket_jid])
        d.qpos[qadr:qadr + 3] += np.array(self.cfg.scenario.rocket_offset_m)
        d.qvel[dadr:dadr + 3] = np.array(self.cfg.scenario.rocket_init_vel_mps)
        d.ctrl[:] = 0.0
        d.xfrc_applied[:] = 0.0
        mj.mj_forward(m, d)
        return self._observe()

    def step(self, tau: np.ndarray, hoist_force_N: float) -> Obs:
        d = self.data
        for k, aid in enumerate(self._aid):
            d.ctrl[aid] = float(tau[k])
        d.xfrc_applied[self._rocket_bid, :] = 0.0
        d.xfrc_applied[self._rocket_bid, 2] = float(hoist_force_N)
        self.mj.mj_step(self.model, d)
        self.mj.mj_forward(self.model, d)  # 让传感器与当前时刻状态一致
        return self._observe()

    def _observe(self) -> Obs:
        mj, m, d = self.mj, self.model, self.data
        fn, ft = np.zeros(2), np.zeros(2)
        ground = False
        f6 = np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]
            pair = {int(c.geom1), int(c.geom2)}
            if self._rocket_gid not in pair:
                continue
            if self._ground_gid in pair:
                ground = True
                continue
            for k, pad in enumerate(self._pad_gids):
                if pad in pair:
                    mj.mj_contactForce(m, d, i, f6)
                    fn[k] += f6[0]
                    ft[k] += math.hypot(f6[1], f6[2])
        return Obs(
            t=float(d.time),
            q=np.array([self._sens("q_left")[0], self._sens("q_right")[0]]),
            dq=np.array([self._sens("dq_left")[0], self._sens("dq_right")[0]]),
            touch=np.array([self._sens("touch_left")[0], self._sens("touch_right")[0]]),
            fn=fn, ft=ft,
            rocket_pos=self._sens("rocket_pos"), rocket_quat=self._sens("rocket_quat"),
            rocket_vel=self._sens("rocket_linvel"), rocket_angvel=self._sens("rocket_angvel"),
            ground_contact=ground,
        )
