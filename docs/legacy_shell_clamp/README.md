# 早期壳体侧向夹持仿真（归档）

本目录归档 TowerCatch 第一阶段的**壳体侧向摩擦夹持模型**技术文档，对应代码位于仓库根目录 [`src/towercatch/`](../../src/towercatch/cli.py)（不含 `rail/` 子包）、配置文件 [`configs/baseline.yaml`](../../configs/baseline.yaml) 与最小 MJCF [`towercatch_minimal.xml`](../../simulation/mjcf/towercatch_minimal.xml)。

当前项目主力结构与动力学方案已切换为[支脚落轨与四旋翼接载动力学模型](../03_rail_and_drone_dynamics.md)（见[系统概念](../01_system_concept.md)对比），本归档保留用于对照位置闭合与主动导纳控制、One Euro 力滤波以及自动化 Preflight 检查。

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
uv run python scripts/run_benchmarks.py
```

返回[文档总索引](../README.md)或[仓库说明](../../README.md)。
