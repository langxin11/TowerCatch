# 早期壳体侧向夹持仿真（归档）

本目录归档 TowerCatch 第一阶段的**壳体侧向摩擦夹持模型**技术文档，对应代码位于仓库根目录 [`src/towercatch/`](../../src/towercatch/cli.py)（不含 `rail/` 子包）、配置文件 [`configs/baseline.yaml`](../../configs/baseline.yaml) 与最小 MJCF [`towercatch_minimal.xml`](../../simulation/mjcf/towercatch_minimal.xml)。

当前项目主力结构与动力学方案已切换为[支脚落轨与四旋翼接载动力学模型](../03_rail_and_drone_dynamics.md)（见[系统演进与等效映射](../01_system_concept.md)对比）。本目录在全仓递进逻辑中承担**双重基线角色**：一方面在 `12 kg` 重载下定量揭示纯摩擦长期承重的安全裕度边界（静态安全系数 `1.51`），另一方面保留了位置闭合、主动导纳控制、One Euro 力滤波、自动化 Preflight 检查，以及原生记录 `fn_l/r`、`ft_l/r`、`slip_max_m`、`slip_speed_final_mps` 与 `friction_utilization_max`（[`src/towercatch/metrics.py`](../../src/towercatch/metrics.py)）的仿真管线，可直接用于**小型触觉指尖平台（合适质量包络内）的受控滑移主动摩擦缓冲验证**及塔架**触轨前滑移预制动**研究。

## 归档文档索引

| 文档 | 内容 |
| --- | --- |
| [几何与坐标](geometry_and_coordinates.md) | 最小 MJCF 的坐标系、关节方向、间隙与垫面几何 |
| [控制流程与算法](workflow_and_control.md) | 接近规划、主动导纳外环、PD 内环与 One Euro 滤波 |
| [MuJoCo 模型说明](mujoco_modeling.md) | 接触正则化参数、传感器映射与吊绳负载方式 |
| [验证与检查计划](validation_plan.md) | Preflight 检查、时间步长敏感性与缺失工况 |
| [控制整定与历史基准](control_tuning_and_analysis.md) | PD/导纳增益整定公式与四大基准场景历史结果 |

## 复现命令

```powershell
uv run towercatch preflight
uv run towercatch run
uv run towercatch preflight --config configs/tactile_controlled_slip.yaml
uv run towercatch run --config configs/tactile_controlled_slip.yaml
uv run python scripts/run_benchmarks.py
```

`tactile_controlled_slip.yaml` 使用 `ControlledSlipController`，在 `1.0 kg` 轻载台架中实现切向/法向比反馈制动与锁止，并输出滑移耗能与接触后制停时间指标。
`slip_energy_dissipated_J` 按一维轴向下降功积分，侧向或扭转滑移时仅作近似；滑移预算耗尽且仍在下降时继续紧急制动。
这些命令依赖仓库 checkout 中的 `configs/` 与桌面级 `simulation/mjcf/`；当前 wheel 打包范围见
[`pyproject.toml`](../../pyproject.toml)，不包含这些默认配置和台架资源。

返回[文档总索引](../README.md)或[仓库说明](../../README.md)。
