"""吊载（无人机吊绳）模型：在火箭质心施加竖直向上的张力 T(t)。

T = W·(1 - f·s(t))，f 为载荷转移比例，s 为 smoothstep(0→1)。
卸载在"双侧法向力都达到 ready_force_N 并保持 ready_hold_s"之后才开始（事件触发）。
只提供竖直力，不引入水平约束；吊绳摆动/横向扰动属于 M4，尚未建模。
README 提醒：在摩擦承载条件未通过验证前，不要把 f=1 的结果当作"已验证的承载捕获"。
"""

from __future__ import annotations

import numpy as np

from .config import HoistCfg
from .plant import Obs


def smoothstep(x: float) -> float:
    x = min(max(x, 0.0), 1.0)
    return x * x * (3.0 - 2.0 * x)


class Hoist:
    def __init__(self, cfg: HoistCfg, weight_N: float):
        self.cfg = cfg
        self.weight_N = weight_N
        self.reset()

    def reset(self) -> None:
        self._ready_since: float | None = None
        self.t_transfer_start: float | None = None

    def tension(self, obs: Obs) -> float:
        c = self.cfg
        if not c.enabled:
            return 0.0
        if self.t_transfer_start is None:
            if float(np.min(obs.touch)) >= c.ready_force_N:
                if self._ready_since is None:
                    self._ready_since = obs.t
                if obs.t - self._ready_since >= c.ready_hold_s:
                    self.t_transfer_start = obs.t
            else:
                self._ready_since = None
        s = 0.0
        if self.t_transfer_start is not None:
            s = smoothstep((obs.t - self.t_transfer_start) / c.transfer_time_s)
        return self.weight_N * (1.0 - c.transfer_fraction * s)
