# 03 支脚落轨与四旋翼接载动力学模型

当前主力动力学模型围绕 [CAD 装配](02_cad_assembly.md) 展开，核心实现收拢在 `src/towercatch/rail/` 下，并提供统一的 CLI 子命令与兼容脚本入口。两套演示从本地 `cad/exports/TowerCatch_parallel.glb` 提取塔架、滑架、左右桁架臂与助推器可视网格，由 [双视角录制模块](../src/towercatch/rail/replay.py) 按同一条 MuJoCo 轨迹更新整机视角和接触近景，按 CAD 尺寸建立接触碰撞体并记录世界系与轨面局部坐标系反力。

## 吊绳辅助的 CAD 名义对中落座仿真

[吊绳落轨仿真模块](../src/towercatch/rail/hoist_catch.py)（CLI：`uv run towercatch cad-sim`，兼容脚本 [simulate_cad_catch.py](../scripts/simulate_cad_catch.py)）验证 12 kg 一级箭体以 0.2 m/s 初速度下降后的双侧支脚落轨与载荷转移。

抱臂电机按关节 PD 跟踪平滑闭合角指令，力矩为 $\tau=1650(q_{\mathrm{ref}}-q)-110\dot q$，限幅 ±120 N·m。距轨面最后 30 mm 内，吊绳逐渐降低张力，给支脚施加预载。双侧轨面反力的原始值和 One Euro 滤波值均持续超过 4 N 达 0.15 s 后，吊绳再用 0.9 s 完成卸载。冲击峰值取原始反力。这个竖向力判据用于决定何时转移载荷，抱臂的转角由 PD 控制。

名义对中运行中，双侧接触发生在 2.181 s，最终卸载段为 2.373–3.273 s。4–5 s 保持阶段，两侧反力始终为正，总反力与 12 kg 箭体重力的最大偏差为 0.0033 N，且全程未触地。该结果来自刚体和等效接触参数模型；偏差扫描、结构吸能与试验标定计划见 [04 接触流程风险与验证路线图](04_validation_roadmap.md)。

## 无人机固连一级火箭的下降演示

[四旋翼接载仿真模块](../src/towercatch/rail/drone_catch.py)（CLI：`uv run towercatch drone-sim`，兼容脚本 [simulate_drone_catch.py](../scripts/simulate_drone_catch.py)）在同一组 CAD 接触面上增加 4 kg 的四旋翼。机体与 12 kg 箭体之间采用固定连接，整个组合体有六个自由度。四个旋翼分别沿机体向上施加推力，各自作用点到中心的偏置产生滚转和俯仰力矩，旋向交替产生偏航反扭矩。单旋翼推力限值为 65 N。无人机的质量、惯量与推力上限为演示参数，模型采用理想执行器。

下降轨迹给出位置、速度和加速度参考。飞控结合加速度前馈、重力补偿和位置/速度反馈计算所需推力方向，姿态与角速度反馈给出力矩，再分配到四个旋翼。抱臂独立通过关节 PD 闭合。支脚接近轨面时，竖向参考延伸到名义落座高度以下 35 mm，以建立支承预载。判断空中跟踪误差时应取首次接触前的数据。

两侧原始与 One Euro 滤波支承力均持续超过 2 N 达 0.15 s 后，飞控在 1 s 内将旋翼推力平滑降为零。此工况在最后保持段核对两侧反力之和与组合重量 156.96 N 的差，并检查单侧持续支承、竖向运动和触地状态。视频使用世界系向上的轨面反力，逐步数据同时保留左右轨局部分量；通过 `uv run towercatch drone-plot` 可导出轨迹跟踪、单旋翼推力分配及双轨载荷转移曲线图（PDF 与 600 DPI PNG）。[视频与复现命令](../README.md#组会演示无人机携一级火箭下降接载)

初始箭体中心距捕获中心的水平距离为 1.66 m，支脚底面高于轨顶 2.40 m。飞控先沿平滑斜降轨迹飞到平座上方，目标竖向间隙为 0.42 m。实测位置、速度与倾角满足悬停条件并持续 0.65 s 后，抱臂才开始闭合。双臂对准后，飞控才开始最后的竖直缓降。四个旋翼沿 X 或 Y 方向测得的外缘总跨度为 1.58 m。

在 1 ms 步长的名义运行中，组合体在 6.40 s 到达轨面上方，水平偏差约 6.5 mm。7.05 s 抱臂开始闭合，8.21 s 双臂对准，13.65 s 双侧落轨。缓降段最大下降速度为 0.122 m/s，触轨前降至 0.059 m/s。14.86 s 旋翼推力降为零，双轨随后持续支承到 19 s。末帧世界系向上的支承力为左轨 77.94 N、右轨 79.02 N。这组数值对应名义工况，接触材料与等效惯量尚待实测标定。

## 承载方式

### 左右轨的力坐标系

`rail_frame_left` 与 `rail_frame_right` 位于各自平座顶面的中心，随抱臂转动。两轨的 **+X 都从铰轴指向臂尖，+Z 都在水平面内垂直于本轨并指向两轨之间**。由右手定则（X × Y = Z），左轨 +Y 竖直向上，右轨 +Y 竖直向下。

![左右轨坐标系的俯视与端视示意图](../assets/diagrams/rail_force_frames_inward_z.png)

`trajectory.csv` 记录的是**轨道施加在支脚上的力**，单位 N。以左轨为例，`rail_l_force_x_N`、`rail_l_force_y_N`、`rail_l_force_z_N` 是接触合力的三个 site 分量。右轨列名用 `r`。两侧的 `force_z` 正值都表示轨道对支脚施力朝内；侧垫对壳体的夹持力属于另一组接触。全局向上的支承力分别等于左轨 `force_y` 和右轨 `-force_y`，视频中的 `support_l_N`、`support_r_N` 均以世界向上为正。

每侧的 `friction_x`、`friction_y`、`friction_z` 列单独累计各接触点的切向摩擦力，再投影到该侧 site。水平平座上的 X、Z 方向分量来自摩擦，导坡处的法向力也可能投影到 X。沿轨摩擦读取 `rail_l_friction_x_N` 或 `rail_r_friction_x_N`；同轴的 `force` 减去 `friction` 可得法向合力在该轴上的分量。

壳体夹持依赖侧向法向力产生的竖向摩擦；接头与轨面方案由轨面法向反力承担竖向重量。在无推力、吊载已卸载且静止时，应有 `support_l_N + support_r_N = mg`。竖向支承并不消除支脚脱轨、单侧落座、结构过载和失去侧向约束的风险。当前 CAD 没有提供已验证的防脱卡扣。

## 几何和碰撞体

[几何参数适配器](../src/towercatch/rail/geometry.py) 直接读取 [catch_geometry.py](../cad/catch_geometry.py) 中的毫米尺寸并统一换算为米，不沿用早期壳体基线的箭体高度。当前落座箭体中心为 (1.26, 0, 1.9875) m，支脚轴沿 Z、半径 0.014 m，平底相对箭体中心高 0.750 m，轨面高 2.7375 m；支脚平底与轨面一致。

支脚采用轴沿 Z 的平底圆柱碰撞体（避免 capsule 圆端对平底落座的几何失真），径向支架独立建模。顶轨平座、两端导坡与侧向缓冲分开建碰撞体；平座长 200 mm、宽 44 mm、高 12 mm。导坡的角度和位置从当前 CAD 尺寸生成。

## 已落地的支脚落座摘要指标（`summary.json`）

`compute_seating_metrics`（定义于 [hoist_catch.py](../src/towercatch/rail/hoist_catch.py)）在吊绳接载与四旋翼接载仿真结束时统一写入以下 7 项落座摘要指标，并在 `tests/test_cad_capture.py` 与 `tests/test_drone_capture.py` 中对名义对称工况完成回归验证：

| 字段名 | 物理含义与计算口径 |
| --- | --- |
| `pin_contact_time_left_s` / `pin_contact_time_right_s` | 左/右支脚竖向反力首次超过 1.0 N 的时刻（s），未接触为 `null` |
| `pin_seating_time_diff_ms` | 左右支脚首次接触时刻差的绝对值（ms） |
| `rail_vertical_force_peak_left` / `rail_vertical_force_peak_right` | 全程原始轨面竖向反力峰值（N） |
| `rocket_max_roll_tilt_deg` | 从任一侧首次接触至仿真结束，箭体绕世界 +X 轴的最大横滚倾角（°） |
| `final_load_on_rails_fraction` | 保持窗口内左右轨平均总支承力与系统总重力 $mg$ 之比 |

非名义偏差工况与后续待验证计划见 [04 接触流程风险与验证路线图](04_validation_roadmap.md)。
