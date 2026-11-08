# TowerCatch 技术文档

项目包含两套需要区分的模型：当前 CAD 是承力接头落在抱臂顶轨上的接载方案；现有 MuJoCo 与控制基准仍是圆柱壳体的侧向摩擦夹持。CAD 的落座外观不能作为动力学接载验证。

## 按需要查阅

- **看当前模型和预览图**：[CAD 装配说明](04_text2cad_workflow.md) 汇总两种姿态、预览图和名义尺寸。[系统概念](01_system_concept.md) 解释接载方式与研究范围。
- **改尺寸或重新导出**：先读 [CAD 装配说明的修改与导出](04_text2cad_workflow.md#修改与导出)，再按表找到参数文件；安装和运行入口见[仓库说明](../README.md)。
- **复核旧夹持仿真**：[几何约定](02_geometry_and_coordinates.md)、[控制流程](03_workflow_and_control.md) 和 [MuJoCo 建模](05_mujoco_modeling.md) 说明模型；[验证计划](06_validation_plan.md) 区分可执行检查和缺失场景；[控制整定](09_control_tuning_and_analysis.md) 保留参数计算和历史结果。
- **研究后续方案**：[物理与缩比](07_physical_theory_and_scaling.md)、[接头与轨面动力学方案](08_pin_and_rail_dynamics_roadmap.md) 和 [台架设计参考](10_hardware_bench_spec.md) 提供理论及待验证设计，不能当作已完成的能力。

## 单位与基线

MuJoCo 和配置使用 SI 单位；CAD 的 STEP/STL 使用 mm，GLB 使用 m。世界系 +Z 向上，+X 从塔架指向箭体，+Y 指向左臂。两个臂关节均以正角度表示张开，索引 0 为左臂、1 为右臂。

壳体夹持基线：替代体高 2 m、直径 0.25 m、质量 12 kg；有效力臂 1.08 m；平行姿态每侧间隙 5 mm；名义接触角约 −0.0046 rad；张开角 0.35 rad；单侧力矩限幅 120 N·m。这些是仿真参数，不是硬件额定能力或制造规格。CAD 的装配标高和尺寸以 04 及当前源码为准。
