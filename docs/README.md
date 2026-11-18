# TowerCatch 技术文档

项目当前主力方案采用参数化 CAD 总装（双下伸承力支脚 + 顶轨承载 + 凸弧侧向缓冲），由 MuJoCo 计算双侧支脚落轨、吊绳卸载及四旋翼携箭进近接载。早期壳体侧向摩擦夹持模型已归档至 [legacy_shell_clamp/](legacy_shell_clamp/README.md)，用于对照位置闭合与主动导纳控制。[演示视频与复现方法](../README.md)

## 文档导航

### 当前主力方案（CAD 总装与落轨动力学）

| 文档 | 内容 |
| --- | --- |
| [01 系统概念](01_system_concept.md) | 支脚落轨接载与早期壳体夹持的承载对比与研究边界 |
| [02 一级助推器 CAD 装配](02_cad_assembly.md) | 两种姿态、预览图、空间桁架抱臂与同轴滑架尺寸及导出方法 |
| [03 支脚落轨与四旋翼接载动力学模型](03_rail_and_drone_dynamics.md) | 吊绳/四旋翼接载工况、数学模型与 $\mathrm{SE}(3)$ 控制方程、左右轨力坐标系及 `summary.json` 指标 |
| [04 接触流程风险与验证路线图](04_validation_roadmap.md) | 待验证的接触风险、缓冲柔度标定与三阶段容差扫描计划 |

### 物理缩比与硬件参考

| 文档 | 内容 |
| --- | --- |
| [05 物理理论推导与缩比理论](05_theory_and_scaling.md) | 多体系统动力学、接触力学正则化与 Froude 缩比边界 |
| [06 实体台架设计参考](06_hardware_bench_spec.md) | 早期结构、驱动与测量候选指标（尚未完成采购与试验校核） |

### 早期壳体夹持模型（归档）

| 文档 | 内容 |
| --- | --- |
| [归档索引](legacy_shell_clamp/README.md) | 早期侧向夹持仿真结构、运行命令与归档说明 |
| [几何与坐标](legacy_shell_clamp/geometry_and_coordinates.md) | 最小 MJCF 坐标、关节方向与垫面位置 |
| [控制流程与算法](legacy_shell_clamp/workflow_and_control.md) | 主动导纳外环、PD 内环与 One Euro 滤波 |
| [MuJoCo 模型说明](legacy_shell_clamp/mujoco_modeling.md) | 最小 MJCF 接触正则化与传感器定义 |
| [验证与检查计划](legacy_shell_clamp/validation_plan.md) | 可执行自检与缺失场景 |
| [控制整定与历史基准](legacy_shell_clamp/control_tuning_and_analysis.md) | 参数整定方法与四大基准工况历史对比 |

## 代码目录对照

| 目录 | 定位 |
| --- | --- |
| [`cad/`](../cad/catch_geometry.py) | CadQuery 参数化总装源码与独立导出环境（`cad/.venv`） |
| [`src/towercatch/flight/`](../src/towercatch/flight/__init__.py) | 独立无塔架四旋翼动力学、Minimum-Snap/8 字轨迹、$\mathrm{SE}(3)$ 飞控及消融评测套件 |
| [`src/towercatch/rail/`](../src/towercatch/rail/__init__.py) | 当前主力支脚落轨、四旋翼携箭接载、网格导出、绘图与视频录制模块 |
| [`src/towercatch/`](../src/towercatch/cli.py) | 统一 CLI 入口及早期壳体夹持仿真、Preflight、导纳控制与参数扫描核心 |
| [`scripts/`](../scripts/verify_all.py) | 命令行兼容薄入口、基准评测与一键全仓验证脚本 `verify_all.py` |
| [`simulation/mjcf/`](../simulation/mjcf/towercatch_minimal.xml) | 早期壳体夹持最小 MJCF 模型 |

## 单位与基线

MuJoCo 和配置使用 SI 单位；CAD 的 STEP/STL 使用 mm，GLB 使用 m。世界系 +Z 向上，+X 从塔架指向箭体，+Y 指向左臂。两个臂关节均以正角度表示张开，索引 0 为左臂、1 为右臂。

早期壳体夹持基线：替代体高 2 m、直径 0.25 m、质量 12 kg；有效力臂 1.08 m；平行姿态每侧间隙 5 mm；名义接触角约 −0.0046 rad；张开角 0.35 rad；单侧力矩限幅 120 N·m。这些是仿真参数，不是硬件额定能力或制造规格。当前 CAD 的装配标高和尺寸以 [02 一级助推器 CAD 装配](02_cad_assembly.md) 与当前源码为准。
