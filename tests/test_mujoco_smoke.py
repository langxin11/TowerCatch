"""需要真实 MuJoCo 的冒烟测试（未安装 mujoco 时自动跳过）。

这些测试在作者沙箱里没有运行过：它们是你本机第一次验证 MJCF 与 MujocoPlant 的依据。
重点检查：模型能编译、初始无接触、两臂符号一致（正力矩 = 张开）、传感器读数合理、能闭环运行。
"""

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from towercatch.config import load_config  # noqa: E402
from towercatch.mujoco_plant import MujocoPlant  # noqa: E402
from towercatch.sim import run  # noqa: E402


@pytest.fixture
def plant():
    return MujocoPlant(load_config("configs/baseline.yaml"))


def test_model_compiles_and_starts_without_contacts(plant):
    obs = plant.reset()
    assert plant.data.ncon == 0, "初始姿态存在接触/穿透"
    assert obs.q == pytest.approx([0.35, 0.35], abs=1e-9)
    assert np.all(obs.touch == 0.0) and not obs.ground_contact
    assert plant.weight_N == pytest.approx(12 * 9.81, rel=1e-6)
    assert plant.mu_eff == pytest.approx(0.8)


def test_positive_torque_opens_both_arms_symmetrically(plant):
    plant.reset()
    obs = None
    for _ in range(100):  # 0.2 s，火箭由吊绳托住
        obs = plant.step(np.array([5.0, 5.0]), plant.weight_N)
    assert obs.q[0] > 0.35 and obs.q[1] > 0.35
    assert obs.q[0] == pytest.approx(obs.q[1], rel=1e-3)


def test_hoist_force_balances_gravity(plant):
    obs0 = plant.reset()
    obs = obs0
    for _ in range(200):
        obs = plant.step(np.zeros(2), plant.weight_N)
    assert abs(obs.rocket_pos[2] - obs0.rocket_pos[2]) < 1e-3


def test_closing_arms_touch_rocket_with_correct_signs(plant):
    plant.reset()
    obs = None
    for _ in range(1500):
        obs = plant.step(np.array([-6.0, -6.0]), plant.weight_N)  # 负力矩 = 闭合；取小值避免剧烈撞击
    assert obs.touch[0] > 1.0 and obs.touch[1] > 1.0
    assert obs.fn[0] > 0 and obs.fn[1] > 0


def test_closed_loop_default_scenario_runs(tmp_path):
    cfg = load_config("configs/baseline.yaml")
    res = run(cfg, "mujoco", out_root=tmp_path, make_plot=True)
    s = res.summary
    assert np.isfinite(res.frame.to_numpy()).all()
    assert s["first_contact_left_s"] is not None and s["first_contact_right_s"] is not None
    assert s["meta"]["plant"] == "mujoco" and "mujoco" in s["meta"]
