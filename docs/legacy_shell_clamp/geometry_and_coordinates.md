# 壳体夹持模型的几何与坐标

本文对应 `simulation/mjcf/towercatch_minimal.xml`，用于复核旧夹持仿真。当前接头与轨面 CAD 的尺寸与装配另见 [02 一级助推器 CAD 装配](../02_cad_assembly.md)，两者的标高和碰撞形状不同。

## 坐标与关节

模型使用 SI 单位。世界 +Z 向上，+X 从塔架指向箭体，+Y 指向左臂。两个关节均以正角表示张开，左臂轴为 +Z，右臂轴为 −Z；两角相等表示对称运动。观测与控制数组中 0 为左侧、1 为右侧。

| 对象 | 实际名称与几何 |
| --- | --- |
| 固定支座 | `tower`，仅显示，不参与碰撞 |
| 左右臂根 | `arm_left_root` / `arm_right_root`，位置 (0.18, ±0.183, 1.0) m |
| 回转关节 | `arm_left_hinge` / `arm_right_hinge`，行程 −0.15…0.65 rad |
| 臂梁 | `arm_left_beam` / `arm_right_beam`，capsule 轴长 1.45 m、半径 0.045 m |
| 侧向垫 | `pad_left_collision` / `pad_right_collision`，box 全尺寸 0.64×0.036×0.14 m |
| 箭体 | `rocket`，自由关节 `rocket_free`；`rocket_cylinder` 半径 0.125 m、高 2 m，初始中心 (1.26, 0, 1.35) m |
| 地面 | `ground`，平面；仿真记录箭体是否触地 |

垫中心距臂根沿局部 X 为 1.08 m；局部 Y 向内偏置 0.035 m。平行姿态 q=0 时，垫内表面距世界中心线 0.130 m，与箭体每侧相隔 5 mm；名义接触角约 −0.0046 rad。箭体 X 与垫长度中心对齐，接触点距垫两端各约 0.32 m，垫远端距臂梁末端轴线仍有 50 mm 余量。

![基准构型俯视示意](../../assets/diagrams/top_view_baseline.png)

关键帧 `open` 将两臂设为 0.35 rad，每侧名义间隙约 364 mm；`parallel` 将两角设为零。两者均应无初始接触。初始箭体底面高 0.35 m，改变高度或下降速度时应确认不会由地面托底造成保持判据误判。

## 修改后的检查

先运行 `uv run towercatch preflight`，再运行 `uv run pytest tests/test_geometry.py tests/test_mujoco_smoke.py`，检查关节方向、间隙、初始接触和驱动力矩符号。对象名称由 `src/towercatch/mjcf_info.py` 与被控对象代码共同使用，改名时需同步。

CAD STEP/STL 使用 mm，导入仿真需要 0.001 缩放；当前最小 MJCF 使用上述几何基元，并未加载 CAD 网格。
