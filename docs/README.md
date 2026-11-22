# TowerCatch 技术文档

项目沿**“全尺寸原型调研与 6-DOF 凸优化仿真 → 桌面级缩比验证机（四旋翼无人机 + 一级火箭助推器 + 塔架抱臂）”**两阶段主线展开：阶段一在 `fullscale` 子域中完成 SpaceX Mechazilla 机理调研、LCvx/SCvx 回收轨迹凸优化与全尺寸 MuJoCo 4.0 双挂耳接触验证；阶段二采用参数化 CAD 总装（双下伸承力支脚 + 顶轨承载 + 凸弧侧向缓冲），由 MuJoCo 计算双侧支脚落轨、吊绳卸载及四旋翼携箭进近接载。早期壳体侧向摩擦夹持模型已归档至 [legacy_shell_clamp/](legacy_shell_clamp/README.md)。[演示视频与复现方法](../README.md)

## 文档导航

### 总体演进总纲

| 文档 | 内容 |
| --- | --- |
| [01 系统演进与等效映射](01_system_concept.md) | 全仓四层递进框架、Froude 缩比瓶颈、四旋翼携箭 7 项同构映射与触觉受控滑移/支脚落座复合捕获逻辑 |

### 阶段一：全尺寸原型调研与 6-DOF 凸优化仿真（`fullscale`）

| 文档 | 内容 |
| --- | --- |
| [全尺寸主线总览](fullscale/README.md) | 四个硬核物理洞察、统一 CLI 运行指南与从全尺寸到桌面级复现的三步演进路线 |
| [01 实现原理深度拆解](fullscale/01_implementation_architecture.md) | 挂耳承重机理、V1 液压长臂 vs V2 机电短臂、缓冲滑轨、GNC 闭环与外海放弃逻辑 |
| [02 核心工程参数与相似缩比手册](fullscale/02_parameters_reference.md) | 公开实测 vs 工程推算参数表、缓冲滑轨刚度阻尼反推与 1:50 Froude 相似缩比映射表 |
| [03 试飞演进与七大工程难题](fullscale/03_flight_history_and_issues.md) | Flight 4–15 复盘、七大真实工程问题与缩比复现四条避坑建议 |
| [04 6-DOF 凸优化与 MuJoCo 4.0 指南](fullscale/04_6dof_convex_mujoco_guide.md) | LCvx + 14 维 SCvx 公式、MuJoCo 接触建模、程序化视觉资产与开源社区 3D 资源许可表 |
| [模型口径与边界说明](fullscale/model_boundaries.md) | 显式区分全尺寸 6-DOF、1:50 Froude、桌面级 12 kg CAD、触觉滑移小平台与早期 1:36 示例口径差异 |

### 阶段二：桌面级缩比验证机（CAD 总装与无人机/落轨动力学）

| 文档 | 内容 |
| --- | --- |
| [02 一级助推器 CAD 装配](02_cad_assembly.md) | 两种姿态、预览图、空间桁架抱臂与同轴滑架尺寸及导出方法 |
| [03 支脚落轨与四旋翼接载动力学模型](03_rail_and_drone_dynamics.md) | 吊绳/四旋翼接载工况、数学模型与 $\mathrm{SE}(3)$ 控制方程、左右轨力坐标系及 `summary.json` 指标 |
| [04 接触流程风险与验证路线图](04_validation_roadmap.md) | 待验证的接触风险、缓冲柔度标定、三阶段容差扫描与跨尺度下沉/触觉受控滑移预制动计划 |

### 物理缩比与硬件参考

| 文档 | 内容 |
| --- | --- |
| [05 跨尺度相似律、接触力学与受控滑移/夹持推导](05_theory_and_scaling.md) | 前置 Froude 缩比边界、MuJoCo 接触正则化、重载摩擦安全边界反证与受控滑移主动耗能包络推导 |
| [06 实体台架设计参考](06_hardware_bench_spec.md) | 早期结构、驱动与测量候选指标（尚未完成采购与试验校核） |

### 侧向接触与受控滑移基线：早期壳体夹持模型（归档与复用）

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
| [`src/towercatch/fullscale/`](../src/towercatch/fullscale/__init__.py) | 阶段一全尺寸 6-DOF 凸优化制导（LCvx+SCvx）、MuJoCo 4.0 接触捕获、绘图、渲染与资产生成 |
| [`simulation/mjcf/fullscale/`](../simulation/mjcf/fullscale/mechazilla_scene.xml) | 全尺寸 146 m OLIT + 72.3 m 助推器 MJCF 场景、STL 精模与 PBR 贴图（随 wheel 打包） |
| [`cad/`](../cad/catch_geometry.py) | 阶段二桌面级验证机 CadQuery 参数化总装源码与独立导出环境（`cad/.venv`） |
| [`src/towercatch/flight/`](../src/towercatch/flight/__init__.py) | 阶段二无塔架四旋翼动力学、Minimum-Snap/8 字轨迹、$\mathrm{SE}(3)$ 飞控及消融评测套件 |
| [`src/towercatch/rail/`](../src/towercatch/rail/__init__.py) | 阶段二支脚落轨、四旋翼携箭接载、网格导出、绘图与视频录制模块 |
| [`src/towercatch/`](../src/towercatch/cli.py) | 统一 CLI 入口、`_maniplot.py` 出版绘图桥接及早期壳体夹持仿真核心 |
| [`scripts/`](../scripts/verify_all.py) | 命令行兼容薄入口、基准评测、文档/打包核验与一键全仓验证脚本 `verify_all.py` |
| [`simulation/mjcf/`](../simulation/mjcf/towercatch_minimal.xml) | 早期壳体夹持最小 MJCF 模型 |

## 单位与基线

MuJoCo 和配置使用 SI 单位；CAD 的 STEP/STL 使用 mm，GLB 使用 m。世界系 +Z 向上，+X 从塔架指向箭体，+Y 指向左臂。两个臂关节均以正角度表示张开，索引 0 为左臂、1 为右臂（全尺寸 `mechazilla_scene.xml` 同样采用 ENU / +Z 向上、+X 离塔、左臂 +Y、右臂 -Y 的右手系，其中右臂张开角取负值，详见 [04 6-DOF 凸优化与接触指南](fullscale/04_6dof_convex_mujoco_guide.md)）。

早期壳体夹持基线：替代体高 2 m、直径 0.25 m、质量 12 kg；有效力臂 1.08 m；平行姿态每侧间隙 5 mm；名义接触角约 −0.0046 rad；张开角 0.35 rad；单侧力矩限幅 120 N·m。这些是仿真参数，不是硬件额定能力或制造规格。当前 CAD 的装配标高和尺寸以 [02 一级助推器 CAD 装配](02_cad_assembly.md) 与当前源码为准；全尺寸与桌面级模型之间的参数边界见 [model_boundaries.md](fullscale/model_boundaries.md)。
