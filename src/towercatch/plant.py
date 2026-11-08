"""被控对象接口：控制器/吊载/指标只依赖 Obs 与 Plant 协议，因此既能接 MuJoCo，也能接玩具模型。

约定（与 MJCF 一致）：索引 0 = 左臂，1 = 右臂；关节角 q > 0 为张开；力的单位 N，力矩 N·m。
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Protocol

import numpy as np


def _z(n: int) -> np.ndarray:
    return np.zeros(n)


@dataclass
class Obs:
    t: float
    q: np.ndarray  # (2,) rad
    dq: np.ndarray  # (2,) rad/s
    touch: np.ndarray  # (2,) N，touch 传感器读数（控制器使用的"真实可得"信号）
    fn: np.ndarray = field(default_factory=lambda: _z(2))  # (2,) N，接触求解器法向力（仅记录）
    ft: np.ndarray = field(default_factory=lambda: _z(2))  # (2,) N，接触切向力合力（仅记录）
    rocket_pos: np.ndarray = field(default_factory=lambda: _z(3))  # m，世界系
    rocket_quat: np.ndarray = field(default_factory=lambda: np.array([1.0, 0, 0, 0]))  # wxyz
    rocket_vel: np.ndarray = field(default_factory=lambda: _z(3))  # m/s
    rocket_angvel: np.ndarray = field(default_factory=lambda: _z(3))  # rad/s
    ground_contact: bool = False  # 火箭是否接触地面


class Plant(Protocol):
    dt: float
    weight_N: float  # 火箭重量 m*g
    mu_eff: float  # pad-火箭有效摩擦系数
    kind: str  # "mujoco" | "toy"

    def reset(self) -> Obs: ...

    def step(self, tau: np.ndarray, hoist_force_N: float) -> Obs:
        """施加关节力矩 tau[2]（N·m）与火箭质心竖直向上的吊绳张力，推进一个 dt。"""
        ...
