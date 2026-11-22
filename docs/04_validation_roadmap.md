# 04 接触流程风险与验证路线图

本文梳理桌面级支脚落轨接载方案中**尚未完成验证**的接触风险、柔度标定项与偏差扫描顺序，并将阶段一（`fullscale`）试飞与 6-DOF 仿真复盘暴露的工程风险映射到阶段二的后续算法与结构下沉计划。已实现的名义刚体演示工况与已落地的 `summary.json` 指标定义见 [03 支脚落轨与四旋翼接载动力学模型](03_rail_and_drone_dynamics.md)。

> [!NOTE]
> 名义对中工况下刚体 MuJoCo 仿真通过保持判据（`held = true`），**不代表**大偏差进近、结构吸能极限或实机材料缓冲已获验证。

## 接触流程与待核查风险

1. **进近和预定位**：滑架锁定，双臂为替代体进入留出空间。CAD 默认转轴 Z=2637.5 mm，轨面 Z=2737.5 mm。实机场景下的定位传感器误差、滑架锁定间隙影响及执行器延迟裕度（对照 [fullscale/03 试飞演进与七大工程难题](fullscale/03_flight_history_and_issues.md) 中“执行器带宽需高于姿态环 $3\sim 5$ 倍以避免 PIO”）尚待引入。
2. **导坡接触**：需要检查 X 向偏差下支脚与两端导坡的碰撞响应。能否顺利滑入平座取决于摩擦系数、下降速度、姿态倾角及斜坡几何，不应预设自动纠偏必然成功。
3. **落座和吸能**：需要联合计算两侧轨面冲击反力、轨下缓冲行程及箭体横滚倾角。
   B1 凸优化进近、B2 轨下弹簧-阻尼支承与抗扰飞控、B3 受控滑移与两段式预制动均已完成**仿真闭环与单元测试落地**，实现与复现命令见下节。
   `rail_damped_support` 仍是 CAD 外观件；动力学已可通过 `rail_compliance=True` 启用独立竖向滑动副，`cad-sim --prebrake` 可启用触轨前侧向缓冲。
   对照全尺寸 6-DOF 复盘（见 [fullscale/03](fullscale/03_flight_history_and_issues.md) 第 3 节第 2 条与 [fullscale/04](fullscale/04_6dof_convex_mujoco_guide.md)），仍需实验核查**单边先触反弹与脱钩倾覆**裕度；
   软接触与支承移动副应分别标定，避免重复计算柔度。受控滑移的物理包络见 [05 第 3.2.3 节](05_theory_and_scaling.md#323-受控滑移主动摩擦耗能包络与四项物理判据)。
4. **侧向稳定**：沿臂长 500 mm 的 R100 凸圆柱缓冲面接触 R125 箭体，两轴正交，名义几何为点接触；实际受压接触斑面积、偏心防晃效果、Stribeck 摩擦特性（受控滑移抑振）及回弹特性仍需材料试验标定。
5. **载荷转移与安全中止判据**：当前仿真以双侧竖向力持续超过阈值作为卸载触发条件。早期设想的“支承达到重量 90% 即卸载”等单一比例门限只能作为待验证阈值，实机安全判据仍需结合姿态倾角、沿轨滑移速度、单侧失载保护，以及对照全尺寸 Commit Gate 思想的**进近超差自动放弃/复飞逻辑**共同设计。

## 建议验证顺序（由简入繁）

1. **静态落座基准**：初始竖直速度为零，支脚平底在轨面上方 5 mm 处自由释放；12 kg 替代体的稳态总反力应稳定收敛至 117.7 N（`final_load_on_rails_fraction` 接近 1.0）。评估承重比例目标（如 $1.0\pm 0.01$）时，需同时考察仿真步长、残余微振动与滤波延迟。
2. **非名义容差扫描**：利用已落地的 `pin_seating_time_diff_ms`、`rail_vertical_force_peak_left/right`、`rocket_max_roll_tilt_deg` 与 `final_load_on_rails_fraction` 指标，测试 X 向 ±20 mm、±50 mm 偏差、航向/滚转角偏差以及单侧先接触工况，记录导坡搭接、峰值反力、反弹与是否脱轨。（[02 CAD 装配](02_cad_assembly.md) 中的 ±80 mm 仅为静态几何包络检查。）
3. **完整动态捕获包线**：在导坡与容差验证通过后，再结合四旋翼轨迹扰动、不同下降速度、风扰与执行器延迟开展蒙特卡洛参数扫描，完成步长收敛性与材料参数敏感性标定后，方可讨论动态捕获包线范围。

## 下一阶段跨尺度算法与结构下沉计划（Stage 1 → Stage 2 闭环）

阶段一（`fullscale`）的研究结论与小型触觉受控滑移验证能力已合流为桌面级验证机的**同源算法与复合缓冲底座**。
以下三条轨道的仿真实现与实机待办分开记录：

1. **B1 凸优化进近制导下沉（Convex Trajectory Down-porting）：仿真闭环与单元测试已落地**。
   - [`src/towercatch/flight/convex_planner.py`](../src/towercatch/flight/convex_planner.py) 的 `ConvexApproachParams`、`plan_convex_approach`
     已为 `16.0 kg` 四旋翼携箭组合体实现含避塔禁飞面、倾角锥、推力上下界与滑翔漏斗约束的 SOCP；
     节点推力上下界保守计入平面旋翼阻力，内部节点增加至多 `3 mm` 避塔裕量，诊断使用每区间 10 段的稠密五次样条采样与真实物理推力。
   - 可与七次 Minimum-Snap 轨迹在同一塔架场景对照；约束、样条导数与捕获闭环回归见 [`test_convex_approach.py`](../tests/test_convex_approach.py)。凸求解器依赖可用 `uv sync --locked --extra fullscale` 安装。

   ```powershell
   uv run towercatch drone-sim --planner convex --max-tilt-deg 12.0 --keepout-x 1.18
   ```

2. **B2 轨下弹簧-阻尼缓冲与抗扰飞控合流：仿真闭环与单元测试已落地**。
   - [`src/towercatch/modules.py`](../src/towercatch/modules.py) 的 `SceneAssemblyConfig(rail_compliance=True)`
     新增 `rail_slide_left` / `rail_slide_right` 滑动副；默认 `rail_stroke_m=0.025`、`rail_stiffness_Npm=12000.0`、`rail_damping_Nsm=440.0`。
   - [`hoist_catch.py`](../src/towercatch/rail/hoist_catch.py) 与 [`drone_catch.py`](../src/towercatch/rail/drone_catch.py)
     均采用按关节名动态解析地址的 `resolve_catch_addrs`；无人机模型另接入 [`DisturbanceCompensator`](../src/towercatch/flight/controller.py)
     （`adaptive` / `dob`，触轨后冻结估计并切换落座水平调姿）与一阶旋翼推力延迟 `motor_tau_s`；DOB 回传延迟后的实际旋翼合力/力矩。
   - `seated` 关键帧静挠度包含每侧 `0.6 kg` 轨车质量，并让支脚压入轨面 `0.5 mm` 以建立双侧支承；回放按两侧独立压缩量驱动承轨与导坡。
   - 模型编译、非对称冲击与抗扰飞控回归见 [`test_rail_compliance_and_disturbed.py`](../tests/test_rail_compliance_and_disturbed.py)。

   ```powershell
   uv run towercatch cad-sim --rail-compliance --descent-speed 0.45 --roll-offset-deg 2.0
   uv run towercatch drone-sim --rail-compliance --compensator dob --disturbed --motor-tau 0.02
   ```

3. **B3 触觉受控滑移主动缓冲与两段式预制动：仿真闭环与单元测试已落地**。
   - [`src/towercatch/controllers.py`](../src/towercatch/controllers.py) 的 `ControlledSlipController`（`controller.type=controlled_slip`）、
     [`configs/tactile_controlled_slip.yaml`](../configs/tactile_controlled_slip.yaml) 与
     [`simulation/mjcf/tactile_slip_bench.xml`](../simulation/mjcf/tactile_slip_bench.xml)
     已实现 `1.0 kg` 轻载台架的切向/法向比反馈制动与锁止；[`metrics.py`](../src/towercatch/metrics.py)
     输出 `slip_energy_dissipated_J`、`arrest_time_after_contact_s`。
     前者为一维轴向下降功积分 $\sum (f_{t,L}+f_{t,R})\max(0,-v_z)\Delta t$，
     在一维竖直制动时精确，存在侧向或扭转滑移时为近似量。滑移预算耗尽且仍在下降时保持紧急制动力，直至下降速度低于制停阈值。
   - [`hoist_catch.py`](../src/towercatch/rail/hoist_catch.py) 已支持两段式侧缓冲 prebrake：触轨即永久释放，且距轨间隙不大于 `0.003 m` 时也提前永久释放。
     曲面接触只投影切向分量计入竖向摩擦；`0.38 m/s` 刚性轨对照的预制动轴向耗能为 `0.2276 J`，单侧轨面峰值由 `471.69 N` 降至 `424.80 N`。
     `toy` / `mujoco` 受控滑移及预制动减冲击回归见 [`test_tactile_controlled_slip.py`](../tests/test_tactile_controlled_slip.py)。

   ```powershell
   uv run towercatch preflight --config configs/tactile_controlled_slip.yaml
   uv run towercatch run --config configs/tactile_controlled_slip.yaml
   uv run towercatch cad-sim --prebrake --descent-speed 0.38
   ```

**实机硬件与实验标定待办项**：

- 物理弹性体的压缩、回弹与 Stribeck 摩擦标定，以及接触正则化与轨下柔度的独立辨识。
- 实机力传感器采样噪声、延迟及闭环带宽标定。
- 室外部署与热/风洞抗扰飞行实验。
- 偏心与多参数蒙特卡洛扫参标定，包括初始位置/姿态、下降速度、摩擦、刚度、阻尼及执行器延迟的耦合影响。
