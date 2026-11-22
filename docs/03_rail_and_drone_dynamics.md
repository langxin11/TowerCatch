# 03 支脚落轨与四旋翼接载动力学模型

当前主力动力学模型围绕 [CAD 装配](02_cad_assembly.md) 展开，核心实现收拢在 `src/towercatch/rail/` 下，并提供统一的 CLI 子命令与兼容脚本入口。两套演示从本地 `cad/exports/TowerCatch_parallel.glb` 提取塔架、滑架、左右桁架臂与助推器可视网格，由 [双视角录制模块](../src/towercatch/rail/replay.py) 按同一条 MuJoCo 轨迹更新整机视角和接触近景，按 CAD 尺寸建立接触碰撞体并记录世界系与轨面局部坐标系反力。

## 吊绳辅助的 CAD 名义对中落座仿真

[吊绳落轨仿真模块](../src/towercatch/rail/hoist_catch.py)（CLI：`uv run towercatch cad-sim`，兼容脚本 [simulate_cad_catch.py](../scripts/simulate_cad_catch.py)）验证 12 kg 一级箭体以 0.2 m/s 初速度下降后的双侧支脚落轨与载荷转移。

抱臂电机按关节 PD 跟踪平滑闭合角指令，力矩为 $\tau=1650(q_{\mathrm{ref}}-q)-110\dot q$，限幅 ±120 N·m。距轨面最后 30 mm 内，吊绳逐渐降低张力，给支脚施加预载。双侧轨面反力的原始值和 One Euro 滤波值均持续超过 4 N 达 0.15 s 后，吊绳再用 0.9 s 完成卸载。冲击峰值取原始反力。这个竖向力判据用于决定何时转移载荷，抱臂的转角由 PD 控制。

名义对中运行中，双侧接触发生在 2.181 s，最终卸载段为 2.373–3.273 s。4–5 s 保持阶段，两侧反力始终为正，总反力与 12 kg 箭体重力的最大偏差为 0.0043 N，且全程未触地。该结果来自刚体和等效接触参数模型；偏差扫描、结构吸能与试验标定计划见 [04 接触流程风险与验证路线图](04_validation_roadmap.md)。

## 无人机固连一级火箭的下降演示

[四旋翼接载仿真模块](../src/towercatch/rail/drone_catch.py)（CLI：`uv run towercatch drone-sim`，兼容脚本 [simulate_drone_catch.py](../scripts/simulate_drone_catch.py)）在同一组 CAD 接触面上增加 4 kg 的四旋翼。机体与 12 kg 箭体之间采用固定连接，整个组合体有六个自由度。仿真中引入 Faessler et al. (2018) 平面线性旋翼气动阻力模型（$d_\perp = 0.18\text{ s}^{-1}$，作用于组合体合成质心）；四个旋翼分别沿机体向上施加推力，各自作用点到中心的偏置产生滚转和俯仰力矩，旋向交替产生偏航反扭矩。单旋翼推力限值为 65 N。无人机的质量、惯量与推力上限为演示参数，执行器默认采用理想瞬时推力响应，也可通过 `--motor-tau` 启用一阶推力延迟。

飞控原型整合 Mellinger & Kumar (2011) 的七次 **Minimum-Snap** 参考轨迹、Faessler et al. (2018) 的含旋翼阻力微分平坦前馈（解析求取 $\mathbf{R}_{d,\mathrm{ff}}, \boldsymbol{\omega}_d, \dot{\boldsymbol{\omega}}_d$）以及 Lee et al. (2010) 的完整 $\mathrm{SE}(3)$ 几何追踪控制律（含角速度误差、陀螺耦合补偿与复合惯量角加速度前馈），最后由混控逆阵分配到四个旋翼。抱臂独立通过关节 PD 闭合。支脚接近轨面时，竖向参考延伸到名义落座高度以下 35 mm，以建立支承预载。判断空中跟踪误差时应取首次接触前的数据。

两侧原始与 One Euro 滤波支承力均持续超过 2 N 达 0.15 s 后，飞控在 1 s 内将旋翼推力平滑降为零。此工况在最后保持段核对两侧反力之和与组合重量 156.96 N 的差，并检查单侧持续支承、竖向运动和触地状态。视频使用世界系向上的轨面反力，逐步数据同时保留左右轨局部分量；通过 `uv run towercatch drone-plot` 可导出轨迹跟踪、单旋翼推力分配及双轨载荷转移曲线图（PDF 与 600 DPI PNG）。[视频与复现命令](../README.md#组会演示无人机携一级火箭下降接载)

初始箭体中心距捕获中心的水平距离为 1.66 m，支脚底面高于轨顶 2.40 m。飞控先沿 5.6 s 的平滑斜降轨迹飞到平座上方，目标竖向间隙为 0.42 m。实测位置、速度与倾角满足悬停条件并持续 0.65 s 后，抱臂才开始闭合。双臂对准后，飞控才开始 8.2 s 的竖直缓降。四个旋翼沿 X 或 Y 方向测得的外缘总跨度为 1.58 m。

在 1 ms 步长的名义运行中，组合体在 5.60 s 到达轨面上方悬停区（悬停与闭臂段水平偏差小于 0.10 mm），全空中段合成质心最大跟踪误差仅水平 0.15 mm、竖向 0.10 mm。6.25 s 抱臂开始闭合，7.41 s 双臂对准，13.51 s 双侧同步落轨。缓降段最大下降速度为 0.121 m/s，触轨前降至 0.054 m/s。13.73 s 触发推力卸载，14.73 s 旋翼推力降为零，双轨随后持续支承到 19 s。末帧世界系向上的支承力为左轨 78.18 N、右轨 78.78 N。这组数值对应名义工况，接触材料与等效惯量尚待实测标定。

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

## 数学模型与控制方程

本节按代码实际计算顺序给出 [hoist_catch.py](../src/towercatch/rail/hoist_catch.py)、[drone_catch.py](../src/towercatch/rail/drone_catch.py) 与 [filters.py](../src/towercatch/filters.py) 中的数学方程与符号对照。相关文献见 [参考资料与设计依据](../references/SOURCES.md#四旋翼飞控负载携行与空中物理交互)。

### 1. 偏心刚性组合体运动学与合成惯量

在四旋翼接载模型中，质量 $m_d = 4.0\text{ kg}$ 的无人机固连在质量 $m_b = 12.0\text{ kg}$ 的箭体局部坐标 $z_d = 1.12\text{ m}$ 处（`DRONE_Z`），组合体总质量为 $m = m_b + m_d = 16.0\text{ kg}$。组合体质心相对箭体原点的体轴偏置矢量（代码中 `offset`）为：

$$
\mathbf{r}_{\mathrm{com}} = \begin{bmatrix} 0 & 0 & \dfrac{z_d m_d}{m} \end{bmatrix}^T = \begin{bmatrix} 0 & 0 & 0.28 \end{bmatrix}^T \text{ m}.
$$

设箭体与无人机各自在自身质心处的主惯量为 $\mathbf{I}_b = \operatorname{diag}(4.05, 4.05, 0.094)\text{ kg}\cdot\text{m}^2$ 与 $\mathbf{I}_d = \operatorname{diag}(0.42, 0.42, 0.78)\text{ kg}\cdot\text{m}^2$。由平行轴定理（$d_b = -0.28\text{ m}$，$d_d = z_d - 0.28 = 0.84\text{ m}$），组合体绕合成质心的等效主转动惯量为：

$$
J_{xx} = J_{yy} = I_{b,xx} + m_b d_b^2 + I_{d,xx} + m_d d_d^2 = 8.2332\text{ kg}\cdot\text{m}^2, \qquad
J_{zz} = I_{b,zz} + I_{d,zz} = 0.874\text{ kg}\cdot\text{m}^2.
$$

由于横滚/俯仰惯量约为偏航惯量的 $9.4$ 倍，内环姿态控制在横滚、俯仰通道需采用远大于偏航通道的刚度与阻尼增益。

`hoist_catch.py` 与 `drone_catch.py` 共用 `resolve_catch_addrs`，按关节名解析广义坐标、速度及控制地址，
统一支持刚性轨模型（`nq=9`）与柔性轨模型（`rail_compliance=True`，`nq=11`）。
MuJoCo 中 `booster` 采用 `freejoint`；令 `d = addrs["free_dof"]`（刚性轨为 `2`，柔性轨为 `4`），
则 `data.qvel[d:d+3]` 为箭体原点在**世界系**下的线速度 $\mathbf{v}_b$，`data.qvel[d+3:d+6]` 为组合体在**箭体局部系**下的角速度 $\boldsymbol{\omega}$。设 $\mathbf{p}_b$（`data.xpos[booster]`）和 $\mathbf{R} \in \mathrm{SO}(3)$（`data.xmat[booster]`）分别为箭体世界位置与旋转矩阵，真实组合体质心位置为 $\mathbf{p}_{\mathrm{com}} = \mathbf{p}_b + \mathbf{R}\mathbf{r}_{\mathrm{com}}$。因参考轨迹 $\mathbf{p}_{\mathrm{ref}}$ 按竖直姿态（$\mathbf{R} = \mathbf{I}_3$）下的箭体中心定义（对应期望质心 $\mathbf{p}_{\mathrm{ref}} + \mathbf{r}_{\mathrm{com}}$），`flight_control` 构造折算位置 `pos` 与世界系质心速度 `com_velocity`：

$$
\tilde{\mathbf{p}} = \mathbf{p}_b + \mathbf{R}\mathbf{r}_{\mathrm{com}} - \mathbf{r}_{\mathrm{com}}, \qquad
\mathbf{v}_{\mathrm{com}} = \mathbf{v}_b + \mathbf{R}(\boldsymbol{\omega} \times \mathbf{r}_{\mathrm{com}}),
$$

从而保证位置误差 $\mathbf{p}_{\mathrm{ref}} - \tilde{\mathbf{p}} \equiv (\mathbf{p}_{\mathrm{ref}} + \mathbf{r}_{\mathrm{com}}) - \mathbf{p}_{\mathrm{com}}$ 与真实合成质心误差恒等。

### 2. 平滑插值、Minimum-Snap 七次轨迹与状态机门控

两套模型共用归一化参数 $s = \operatorname{clip}(\tau, 0, 1)$。三次 Hermite 平滑函数 `smooth`（首末一阶导为零）用于抱臂闭合、吊绳预载及推力/吊载斜坡卸载：

$$
\sigma(s) = 3s^2 - 2s^3.
$$

抱臂参考转角与关节 PD 伺服力矩（左/右臂 $i \in \{L, R\}$）为：

$$
q_{\mathrm{ref}}(t) = q_{\mathrm{open}} + (q_{\mathrm{closed}} - q_{\mathrm{open}})\,\sigma\!\left(\frac{t - t_{\mathrm{close}}}{T_{\mathrm{close}}}\right), \qquad
\tau_i = \operatorname{clip}\!\left(1650\,(q_{\mathrm{ref}} - q_i) - 110\,\dot{q}_i,\; -120,\; 120\right)\text{ N}\cdot\text{m},
$$

其中 $q_{\mathrm{open}} = 0.35\text{ rad}$，$q_{\mathrm{closed}} = 0.002\text{ rad}$，$T_{\mathrm{close}} = 1.15\text{ s}$。

四旋翼三维参考轨迹 `min_snap`（Mellinger & Kumar 2011）采用首末位置、速度、加速度与加加速度（Jerk）均连续的 **Minimum-Snap 七次多项式**（设分段起点 $\mathbf{p}_0$、总位移 $\Delta\mathbf{p}$、分段时长 $T$，$s = \operatorname{clip}((t - t_0)/T, 0, 1)$，两端边界以外高阶导数为零）：

$$
\begin{aligned}
\sigma_7(s) &= 35s^4 - 84s^5 + 70s^6 - 20s^7, \qquad
\mathbf{p}_{\mathrm{ref}}(t) = \mathbf{p}_0 + \sigma_7(s)\,\Delta\mathbf{p}, \\
\mathbf{v}_{\mathrm{ref}}(t) &= \frac{140s^3(1 - s)^3}{T}\,\Delta\mathbf{p}, \qquad
\mathbf{a}_{\mathrm{ref}}(t) = \frac{420s^2(1 - s)^2(1 - 2s)}{T^2}\,\Delta\mathbf{p}, \\
\mathbf{j}_{\mathrm{ref}}(t) &= \frac{840s(1 - s)(1 - 5s + 5s^2)}{T^3}\,\Delta\mathbf{p}, \qquad
\mathbf{s}_{\mathrm{ref}}(t) = \frac{840(1 - 12s + 30s^2 - 20s^3)}{T^4}\,\Delta\mathbf{p}.
\end{aligned}
$$

- **进近悬停段**（$t_{\mathrm{desc}}$ 未触发）：$\mathbf{p}_0 = \mathbf{p}_{\mathrm{start}}$，$\Delta\mathbf{p} = \mathbf{p}_{\mathrm{station}} - \mathbf{p}_{\mathrm{start}}$，$T_{\mathrm{approach}} = 5.6\text{ s}$；
- **竖直缓降预压段**（$t \ge t_{\mathrm{desc}}$）：$\mathbf{p}_0 = \mathbf{p}_{\mathrm{station}}$，$\Delta\mathbf{p} = (\mathbf{p}_{\mathrm{seat}} - [0, 0, 0.035]^T) - \mathbf{p}_{\mathrm{station}}$，$T_{\mathrm{descent}} = 8.2\text{ s}$（向轨面以下延伸 $35\text{ mm}$ 建立接触预载，峰值下沉速度约 $0.121\text{ m/s}$）。

四旋翼阶段推进由以下闭环门限依次触发：

1. **悬停稳定门限**（触发抱臂闭合时刻 $t_{\mathrm{close}}$）：当 $t \ge 5.6\text{ s}$ 且同时满足 $\|\mathbf{p}_b - \mathbf{p}_{\mathrm{station}}\|_2 < 0.018\text{ m}$、$\|\mathbf{v}_b\|_2 < 0.025\text{ m/s}$、$R_{33} > \cos 1^\circ$ 持续 $0.65\text{ s}$；
2. **双臂对准门限**（触发竖直缓降时刻 $t_{\mathrm{desc}}$）：$\max_{i \in \{L, R\}} |q_i - q_{\mathrm{closed}}| < 0.003\text{ rad}$；
3. **双轨落座卸载门限**（触发载荷转移时刻 $t_{\mathrm{trans}}$）：原始支承力与滤波支承力同时满足 $\min(F_{\mathrm{sup},L}, F_{\mathrm{sup},R}) > F_{\mathrm{th}}$ 且 $\min(\hat{F}_{\mathrm{sup},L}, \hat{F}_{\mathrm{sup},R}) > F_{\mathrm{th}}$ 持续 $0.15\text{ s}$（四旋翼工况 $F_{\mathrm{th}} = 2.0\text{ N}$，吊绳工况 $F_{\mathrm{th}} = 4.0\text{ N}$）。

### 3. 含旋翼阻力的微分平坦前馈与 SE(3) 几何跟踪控制

[drone_catch.py](../src/towercatch/rail/drone_catch.py) 依据 **Mellinger (2011) + Faessler (2018) + Lee (2010)** 构建**计及旋翼阻力的微分平坦 $\mathrm{SE}(3)$ 几何控制器**（简称**计阻平坦 $\mathrm{SE}(3)$**），模块组成如下：

1. **平面线性旋翼气动阻力模型（`apply_rotor_drag`）**：
   设旋翼桨盘面内等效线性阻尼矩阵为 $\mathbf{D} = \operatorname{diag}(d_\perp, d_\perp, 0)$（代码取 `ROTOR_DRAG_COEFF` $d_\perp = 0.18\text{ s}^{-1}$），物理气动阻力沿合成质心施加于 MuJoCo 多体（`mj_applyFT` 作用于 `subtree_com[booster]`）：
   $$
   \mathbf{F}_{\mathrm{drag}} = -m\,\mathbf{R}\mathbf{D}\mathbf{R}^T\mathbf{v}_{\mathrm{com}} = -m\,d_\perp\!\left(\mathbf{I}_3 - \mathbf{b}_3\mathbf{b}_3^T\right)\mathbf{v}_{\mathrm{com}},
   $$
   其中 $\mathbf{b}_3 = \mathbf{R}\mathbf{e}_3$ 为机体推力轴方向矢量。

2. **含旋翼阻力的微分平坦前馈（`flatness_feedforward` 与 `unit_with_derivs`）**：
   由参考线速度、加速度、加加速度与加加加速度构造成对矢量（固定期望航向对齐世界 $+X$ 轴 $\mathbf{e}_1 = [1, 0, 0]^T$）：
   $$
   \boldsymbol{\xi}_{\mathrm{ref}} = \mathbf{a}_{\mathrm{ref}} + g\mathbf{e}_3 + d_\perp\mathbf{v}_{\mathrm{ref}}, \qquad
   \dot{\boldsymbol{\xi}}_{\mathrm{ref}} = \mathbf{j}_{\mathrm{ref}} + d_\perp\mathbf{a}_{\mathrm{ref}}, \qquad
   \ddot{\boldsymbol{\xi}}_{\mathrm{ref}} = \mathbf{s}_{\mathrm{ref}} + d_\perp\mathbf{j}_{\mathrm{ref}}.
   $$
   经单位化一、二阶导数算子 `unit_with_derivs` 逐级求导得到正交参考姿态阵 $\mathbf{R}_{d,\mathrm{ff}} = [\mathbf{b}_{1,\mathrm{ff}}\;\mathbf{b}_{2,\mathrm{ff}}\;\mathbf{b}_{3,\mathrm{ff}}]$ 及其一、二阶时间导数，从而解析给出参考体轴角速度 $\boldsymbol{\omega}_d$ 与角加速度 $\dot{\boldsymbol{\omega}}_d$：
   $$
   \boldsymbol{\omega}_d = \left(\mathbf{R}_{d,\mathrm{ff}}^T\dot{\mathbf{R}}_{d,\mathrm{ff}}\right)^\vee, \qquad
   \dot{\boldsymbol{\omega}}_d = \frac{1}{2}\left(\mathbf{R}_{d,\mathrm{ff}}^T\ddot{\mathbf{R}}_{d,\mathrm{ff}} - \ddot{\mathbf{R}}_{d,\mathrm{ff}}^T\mathbf{R}_{d,\mathrm{ff}}\right)^\vee.
   $$

3. **外环期望推力方向与总推力投影（`flight_control`）**：
   外环先计算包含加速度前馈、重力补偿与位置/速度反馈的期望比力指令 $\mathbf{a}_{\mathrm{cmd}}$，再叠加上旋翼阻力补偿矢量 $\boldsymbol{\xi}_{\mathrm{des}}$ 决定期望体轴朝向 $\mathbf{b}_{3d}$ 与正交期望姿态 $\mathbf{R}_d$；因 $d_z = 0$ 时体轴方向气动阻力为零，总推力沿实际体轴 $\mathbf{b}_3 = \mathbf{R}\mathbf{e}_3$ 投影中阻力项 $d_\perp\mathbf{b}_3^T\mathbf{v}_{\mathrm{com}}$ 严格消去：
   $$
   \mathbf{a}_{\mathrm{cmd}} = \mathbf{a}_{\mathrm{ref}} + g\mathbf{e}_3 + \mathbf{K}_p(\mathbf{p}_{\mathrm{ref}} - \tilde{\mathbf{p}}) + \mathbf{K}_v(\mathbf{v}_{\mathrm{ref}} - \mathbf{v}_{\mathrm{com}}), \qquad
   \boldsymbol{\xi}_{\mathrm{des}} = \mathbf{a}_{\mathrm{cmd}} + d_\perp\mathbf{v}_{\mathrm{com}},
   $$
   $$
   \mathbf{b}_{3d} = \frac{\boldsymbol{\xi}_{\mathrm{des}}}{\|\boldsymbol{\xi}_{\mathrm{des}}\|_2}, \qquad
   \mathbf{b}_{2d} = \frac{\mathbf{b}_{3d} \times \mathbf{e}_1}{\|\mathbf{b}_{3d} \times \mathbf{e}_1\|_2}, \qquad
   \mathbf{R}_d = \begin{bmatrix} \mathbf{b}_{2d}\times\mathbf{b}_{3d} & \mathbf{b}_{2d} & \mathbf{b}_{3d} \end{bmatrix}, \qquad
   f = m\,\mathbf{a}_{\mathrm{cmd}}^T (\mathbf{R}\mathbf{e}_3),
   $$
   其中 $\mathbf{K}_p = \operatorname{diag}(4.0, 4.0, 14.0)\text{ s}^{-2}$，$\mathbf{K}_v = \operatorname{diag}(3.8, 3.8, 6.0)\text{ s}^{-1}$。

4. **完整 $\mathrm{SO}(3)$ 几何姿态误差与复合惯量前馈**：
   采用 Lee (2010) 标准几何误差与陀螺/期望角加速度全前馈律：
   $$
   \mathbf{e}_R = \frac{1}{2}\left(\mathbf{R}_d^T\mathbf{R} - \mathbf{R}^T\mathbf{R}_d\right)^\vee, \qquad
   \mathbf{e}_\omega = \boldsymbol{\omega} - \mathbf{R}^T\mathbf{R}_d\boldsymbol{\omega}_d,
   $$
   $$
   \mathbf{M}_b = -\mathbf{K}_R \mathbf{e}_R - \mathbf{K}_\omega \mathbf{e}_\omega + \boldsymbol{\omega} \times (\mathbf{J}_{\mathrm{com}}\boldsymbol{\omega}) - \mathbf{J}_{\mathrm{com}}\!\left(\hat{\boldsymbol{\omega}}\mathbf{R}^T\mathbf{R}_d\boldsymbol{\omega}_d - \mathbf{R}^T\mathbf{R}_d\dot{\boldsymbol{\omega}}_d\right),
   $$
   其中算子 $(\cdot)^\vee : \mathfrak{so}(3) \to \mathbb{R}^3$ 将反对称矩阵 $\mathbf{S}$ 映射为 $[S_{32}, S_{13}, S_{21}]^T$，$\mathbf{J}_{\mathrm{com}} = \operatorname{diag}(8.2332, 8.2332, 0.874)\text{ kg}\cdot\text{m}^2$，$\mathbf{K}_R = \operatorname{diag}(500, 500, 12)\text{ N}\cdot\text{m/rad}$，$\mathbf{K}_\omega = \operatorname{diag}(100, 100, 4)\text{ N}\cdot\text{m}\cdot\text{s/rad}$。

5. **四旋翼推力混控分配（`MIXER_INV`）**：
   四具旋翼对称布置在 $(x_k, y_k) \in \{(\pm 0.52, \pm 0.52)\}\text{ m}$，偏航反扭矩等效臂长 $c_k = (-1)^{k-1}\times 0.018\text{ m}$。由于单桨推力 $u_k$ 沿体轴 $+\mathbf{b}_3$，其相对合成质心的竖向高度差在叉乘 $\mathbf{r}_k \times (u_k\mathbf{e}_3)$ 中严格消去，故总推力与三轴体力矩满足线性混控关系：
   $$
   \begin{bmatrix} f \\ M_{b,x} \\ M_{b,y} \\ M_{b,z} \end{bmatrix}
   =
   \underbrace{
   \begin{bmatrix}
   1 & 1 & 1 & 1 \\
   y_1 & y_2 & y_3 & y_4 \\
   -x_1 & -x_2 & -x_3 & -x_4 \\
   c_1 & c_2 & c_3 & c_4
   \end{bmatrix}
   }_{\mathbf{M}}
   \begin{bmatrix} u_1 \\ u_2 \\ u_3 \\ u_4 \end{bmatrix}, \qquad
   \mathbf{u} = \operatorname{clip}\!\left(\mathbf{M}^{-1}\begin{bmatrix} f \\ \mathbf{M}_b \end{bmatrix},\; 0,\; 65\text{ N}\right).
   $$

下表对比了当前已落地的计阻平坦 $\mathrm{SE}(3)$ 控制器与后续面向实机台架的扩展方向：

| 模块项 | 当前计阻平坦 $\mathrm{SE}(3)$ 控制器 | 后续实机拓展方向 |
| --- | --- | --- |
| 轨迹与平坦前馈 | 七次 Minimum-Snap / SOCP 凸优化进近 + 含平面线性旋翼阻力的解析 $(\mathbf{R}_{d,\mathrm{ff}}, \boldsymbol{\omega}_d, \dot{\boldsymbol{\omega}}_d)$（Mellinger 2011, Faessler 2018） | 多航点样条优化 + 含偏航轨迹与风速预览的自适应前馈 |
| 姿态与惯性控制 | $\mathbf{e}_R$、$\mathbf{e}_\omega$ 反馈 + 陀螺耦合 + 复合惯量 $\mathbf{J}_{\mathrm{com}}$ 角加速度前馈（Lee 2010） | 在已接入的 Adaptive / DOB 基础上，实机辨识未知质量/质心偏差（Goodarzi 2015） |
| 执行器与抗风扰 | 可选一阶旋翼推力延迟、Adaptive / DOB 抗扰 + 平面旋翼阻力 $d_\perp = 0.18\text{ s}^{-1}$ | 实机电机延迟标定 + 阵风 INDI / $\mathcal{L}_1$-NMPC 推力饱和约束控制（Tal 2021, Hanover 2022） |
| 触轨卸载控制 | 轨面支承力达阈值后按预设 $\sigma(\cdot)$ 开环衰减推力 | 机载动量外力螺旋观测 + 无源接触阻抗闭环卸载（Tomić 2017, Yüksel 2019） |

### 4. 接触力坐标变换与平滑载荷转移

在 `contact_loads`（[hoist_catch.py](../src/towercatch/rail/hoist_catch.py)）中，`mj_contactForce` 返回第 $i$ 个接触点在接触局部系 $\mathbf{C}_i = [\mathbf{n}_i^T;\, \mathbf{t}_{1,i}^T;\, \mathbf{t}_{2,i}^T] \in \mathrm{SO}(3)$ 下由 `geom1` 指向 `geom2` 的三维力 $\mathbf{f}_{c,i} = [f_{n,i}, f_{t1,i}, f_{t2,i}]^T$。定义方向号 $s_i = +1$（若 `geom2` 为支脚）或 $-1$（若 `geom1` 为支脚），单侧轨道（含平座与两端导坡接触集合 $\mathcal{C}_k$，$k \in \{L, R\}$）施加在支脚上的世界系合力、摩擦力与局部轨系投影分别为：

$$
\mathbf{F}_{w,k} = \sum_{i \in \mathcal{C}_k} s_i \mathbf{C}_i^T \mathbf{f}_{c,i}, \qquad
\mathbf{F}_{w,\mathrm{fric},k} = \sum_{i \in \mathcal{C}_k} s_i \begin{bmatrix} \mathbf{t}_{1,i} & \mathbf{t}_{2,i} \end{bmatrix} \begin{bmatrix} f_{t1,i} \\ f_{t2,i} \end{bmatrix},
$$

$$
F_{\mathrm{sup},k} = \mathbf{e}_3^T \mathbf{F}_{w,k}, \qquad
\mathbf{F}_{\mathrm{rail},k} = \mathbf{R}_{\mathrm{site},k}^T \mathbf{F}_{w,k}, \qquad
\mathbf{F}_{\mathrm{rail,fric},k} = \mathbf{R}_{\mathrm{site},k}^T \mathbf{F}_{w,\mathrm{fric},k},
$$

其中 $\mathbf{R}_{\mathrm{site},k}$ 为 `rail_frame_left` 或 `rail_frame_right` 的世界旋转矩阵。

载荷转移阶段（`transfer`）均采用 $\sigma(\cdot)$ 平滑过渡至零：
- **吊绳接载模型**（设距落座高度差 $\Delta z = z_b - z_{\mathrm{seat}}$，箭体重力 $W_b = m_b g = 117.72\text{ N}$）：接触前最后 $30\text{ mm}$ 内先留出 $18\%$ 重力预载，触发 $t_{\mathrm{trans}}$ 后在 $0.9\text{ s}$ 内卸载完毕：
  $$
  T_{\mathrm{hoist}}(t) =
  \begin{cases}
  W_b\left[1 - 0.18\,\sigma\!\left(\dfrac{0.03 - \Delta z}{0.03}\right)\right], & t < t_{\mathrm{trans}}, \\[8pt]
  0.82\,W_b\left[1 - \sigma\!\left(\dfrac{t - t_{\mathrm{trans}}}{0.9}\right)\right], & t \ge t_{\mathrm{trans}}.
  \end{cases}
  $$
- **四旋翼接载模型**：记录触发时刻的四旋翼指令 $\mathbf{u}_{\mathrm{rel}} = \mathbf{u}(t_{\mathrm{trans}}^-)$，在 $T_{\mathrm{trans}} = 1.0\text{ s}$ 内同步归零：
  $$
  \mathbf{u}(t) = \mathbf{u}_{\mathrm{rel}}\left[1 - \sigma\!\left(\frac{t - t_{\mathrm{trans}}}{T_{\mathrm{trans}}}\right)\right], \qquad t \ge t_{\mathrm{trans}}.
  $$

### 5. 因果 One Euro 力滤波

`OneEuroFilter`（[filters.py](../src/towercatch/filters.py)，默认参数见 [baseline.yaml](../configs/baseline.yaml)：$f_{c,\min} = 8.0\text{ Hz}$，$f_{c,\max} = 60.0\text{ Hz}$，$f_{c,d} = 10.0\text{ Hz}$，$\beta = 4.0\text{ Hz/(N/s)}$）对左右支承力独立执行因果三点中值去毛刺与速率自适应一阶低通：

$$
x_n = \operatorname{median}(F_n, F_{n-1}, F_{n-2}), \qquad
\alpha(f_c, \Delta t) = 1 - \exp(-2\pi f_c \Delta t),
$$

$$
\hat{\dot{x}}_n = \hat{\dot{x}}_{n-1} + \alpha(f_{c,d}, \Delta t)\!\left(\frac{x_n - \hat{F}_{n-1}}{\Delta t} - \hat{\dot{x}}_{n-1}\right),
$$

$$
f_{c,n} = \operatorname{clip}\!\left(f_{c,\min} + \beta |\hat{\dot{x}}_n|,\; f_{c,\min},\; f_{c,\max}\right), \qquad
\hat{F}_n = \hat{F}_{n-1} + \alpha(f_{c,n}, \Delta t)\,(x_n - \hat{F}_{n-1}).
$$

冲击期间 $|\hat{\dot{x}}_n|$ 增大，截止频率上调以降低相位滞后；稳态保持期间 $|\hat{\dot{x}}_n| \to 0$，截止频率回落至 $f_{c,\min}$ 抑制高频数值抖动。

### 6. 跨尺度合流扩展：SOCP 凸优化进近、阻尼滑轨与触轨前预制动

- **B1 凸优化进近**：[`convex_planner.py`](../src/towercatch/flight/convex_planner.py) 中的 `ConvexApproachParams`、`plan_convex_approach`
  已实现 SOCP，包含避塔禁飞面、倾角锥、物理推力保守上下界与滑翔漏斗节点约束；`--planner convex` 替换进近段参考，后续缓降与落座门控保持原流程。
  对平面旋翼阻力 $\mathbf F_{\mathrm{drag}}=-md(I-\mathbf b_3\mathbf b_3^T)\mathbf v$，令
  $\boldsymbol\xi=\mathbf a+g\mathbf e_3+d\mathbf v$、$\mathbf b_3=\boldsymbol\xi/\|\boldsymbol\xi\|_2$，实际总推力为
  $T=m(\|\boldsymbol\xi\|_2-d\,\boldsymbol\xi^T\mathbf v/\|\boldsymbol\xi\|_2)$。
  因此各节点采用 $\|\boldsymbol\xi\|_2+d\|\mathbf v\|_2\le T_{\max}/m$ 和
  $\xi_z-d\|\mathbf v\|_2\ge T_{\min}/m$；默认 $T_{\max}=0.85\times4\times65=221\,\mathrm N$、$T_{\min}/m=0.35g$。
  内部节点在两端均高于避塔界面时增加 `min(0.003 m, 0.25 × 端点最小净距)` 裕量，边界节点保持原界面。
  摘要的倾角、真实物理推力及最小 X/Z 在每节点区间细分 10 段的五次 FOH 样条上统计（61 节点共 601 点）；
  该稠密检查是离散诊断，不构成任意时刻的解析安全证明。
- **B2 阻尼滑轨与抗扰飞控**：[`modules.py`](../src/towercatch/modules.py) 通过 `rail_compliance=True` 增加
  `rail_slide_left` / `rail_slide_right`，每侧刚度 `12000 N/m`、阻尼 `440 N·s/m`、压缩行程 `0.025 m`。
  无人机模型支持 `DisturbanceCompensator`（`adaptive` / `dob`）与 `motor_tau_s` 一阶推力延迟；DOB 使用延迟和限幅后的实际旋翼合力/力矩。
  启用补偿时，触轨后永久冻结估计并采用水平目标姿态，避免把支承力当成空中扰动继续补偿。
  `seated` 关键帧的每侧静挠度为 $z_s=-\min(0.025,(0.6+M/2)g/12000)$ m，$M$ 为被支承总质量，
  `0.6 kg` 为每侧轨车质量；箭体随轨下移并额外压入 `0.0005 m`，以建立正则化双侧接触。
  演示回放分别驱动左右承轨与入口/出口导坡，按各侧轨位移计算支脚间隙。
  以下命令联合验证凸优化进近、柔性轨、受扰 DOB 与 `0.02 s` 旋翼延迟：

  ```powershell
  uv run towercatch drone-sim --planner convex --rail-compliance --compensator dob --disturbed --motor-tau 0.02
  ```

- **B3 两段式预制动**：[`hoist_catch.py`](../src/towercatch/rail/hoist_catch.py) 的 `--prebrake` 先用侧缓冲摩擦减速，
  触轨或距轨间隙不大于 `0.003 m` 后永久释放，再由支脚落座承重。
  刚性轨、零横滚偏置、初始下降速度 `0.38 m/s` 的同条件对照中，左右轨较大的单侧竖向峰值由 `471.69 N` 降至 `424.80 N`；两工况均通过保持判据。
  修正曲面缓冲接触的投影后，`prebrake_dissipated_J` 为 `0.2276 J`，只累计切向力的世界 +Z 分量所做的轴向功；
  曲面法向力的竖直分量不再计为摩擦。预制动峰值单侧法向力为 `118.01 N`，上述轨面冲击峰值保持不变。
  轻载 `ControlledSlipController` 的独立验证见 [05 第 3.2.3 节](05_theory_and_scaling.md#323-受控滑移主动摩擦耗能包络与四项物理判据)。

  ```powershell
  uv run towercatch cad-sim --descent-speed 0.38
  uv run towercatch cad-sim --prebrake --descent-speed 0.38
  ```

三条轨道均已完成仿真闭环与单元测试；硬件、摩擦及传感器标定待办见 [04 验证路线图](04_validation_roadmap.md)。

## 已落地的支脚落座摘要指标（`summary.json`）

`compute_seating_metrics`（定义于 [hoist_catch.py](../src/towercatch/rail/hoist_catch.py)）在吊绳接载与四旋翼接载仿真结束时统一写入以下 7 项落座摘要指标，并在 `tests/test_cad_capture.py` 与 `tests/test_drone_capture.py` 中对名义对称工况完成回归验证：

| 字段名 | 物理含义与计算口径 |
| --- | --- |
| `pin_contact_time_left_s` / `pin_contact_time_right_s` | 左/右支脚竖向反力首次超过 1.0 N 的时刻（s），未接触为 `null` |
| `pin_seating_time_diff_ms` | 左右支脚首次接触时刻差的绝对值（ms） |
| `rail_vertical_force_peak_left` / `rail_vertical_force_peak_right` | 全程原始轨面竖向反力峰值（N） |
| `rocket_max_roll_tilt_deg` | 从任一侧首次接触至仿真结束，箭体绕世界 +X 轴的最大横滚倾角（°） |
| `final_load_on_rails_fraction` | 保持窗口内左右轨平均总支承力与系统总重力 $mg$ 之比 |

设箭体单位四元数为 $\mathbf{q} = (q_w, q_x, q_y, q_z)$（对应体轴 $+Z$ 在世界系下的方向余弦 $\mathbf{R}\mathbf{e}_3 = [2(q_x q_z + q_w q_y),\, 2(q_y q_z - q_w q_x),\, 1 - 2(q_x^2 + q_y^2)]^T$），上表横滚倾角与四旋翼摘要中的空间总倾角 `unpowered_max_tilt_deg` 分别按以下两式解算：

$$
\theta_{\mathrm{roll}} = \operatorname{atan2}\!\left(\left|2(q_w q_x - q_y q_z)\right|,\; 1 - 2(q_x^2 + q_y^2)\right), \qquad
\theta_{\mathrm{tilt}} = \arccos\!\left(\operatorname{clip}\!\left(1 - 2(q_x^2 + q_y^2),\; -1,\; 1\right)\right).
$$

## 可插拔 `MjSpec` 子模块拼装与双构型自由飞行评测（`modules` 与 `flight`）

桌面级缩比验证机主线（`rail` 与 `flight`）的 MuJoCo 仿真场景已统一收敛为 [`src/towercatch/modules.py`](../src/towercatch/modules.py) 中的四套可插拔 `mujoco.MjSpec` 子模块，可通过 `SceneAssemblyConfig` 与 `compose_sim_spec` 自由插拔组合（阶段一全尺寸 6-DOF 场景独立定义于 [`simulation/mjcf/fullscale/mechazilla_scene.xml`](../simulation/mjcf/fullscale/mechazilla_scene.xml)）：
- **`make_arena_spec`（场地底座）**：地坪几何、`tower_mount` 塔架挂点与 `craft_spawn` 飞行器生成挂点；
- **`make_tower_spec`（塔架双臂）**：左右抱臂、铰链限位、电机、导坡斜坡、顶轨平面与弧形侧缓冲垫；
- **`make_booster_spec`（一级箭体）**：`12.0 kg`、`2.0 m` 箭体壳体、可选双侧捕获支脚与顶部 `drone_mount` 接口；
- **`make_quadrotor_spec`（四旋翼本体）**：`4.0 kg` 机架、4 路推进点与动力执行器、底部 `payload_mount` 接口。

上述子模块支持统一拼装出「无塔架裸四旋翼（`4.0 kg`）」「无塔架携箭组合体（`16.0 kg`）」「塔架+吊绳箭体」「塔架+携箭四旋翼」及「塔架+裸机巡检」等全部构型；[`src/towercatch/rail/hoist_catch.py`](../src/towercatch/rail/hoist_catch.py)、[`src/towercatch/rail/drone_catch.py`](../src/towercatch/rail/drone_catch.py) 与 [`src/towercatch/flight/dynamics.py`](../src/towercatch/flight/dynamics.py) 均直接由同一 `compose_sim_spec` 驱动。

### 惯量归一化 $\mathrm{SE}(3)$ 内环与抗扰补偿律

为同时适配不带箭体（$\mathbf{J}_d = \operatorname{diag}(0.42, 0.42, 0.78)\text{ kg}\cdot\text{m}^2$）与带箭体（$\mathbf{J}_c = \operatorname{diag}(8.235, 8.235, 0.874)\text{ kg}\cdot\text{m}^2$）约 $19.6\times$ 的俯仰/横滚惯量跨度，[controller.py](../src/towercatch/flight/controller.py) 以名义携箭组合体（$m_{\mathrm{ref}} = 16.0\text{ kg}$，$\mathbf{J}_{\mathrm{ref}} = \mathbf{J}_c$）为基准对姿态内环与自适应律实施尺度归一化（在携箭名义构型下缩放系数严格为 $1.0$）：

$$
\mathbf{K}_R^{\mathrm{eff}} = \mathbf{K}_R \odot \frac{\mathbf{J}_{\mathrm{ctrl}}}{\mathbf{J}_{\mathrm{ref}}}, \qquad
\mathbf{K}_\omega^{\mathrm{eff}} = \mathbf{K}_\omega \odot \frac{\mathbf{J}_{\mathrm{ctrl}}}{\mathbf{J}_{\mathrm{ref}}}, \qquad
\boldsymbol{\gamma}_f^{\mathrm{eff}} = \boldsymbol{\gamma}_f \sqrt{\frac{m_{\mathrm{ctrl}}}{m_{\mathrm{ref}}}}, \qquad
\boldsymbol{\gamma}_M^{\mathrm{eff}} = \boldsymbol{\gamma}_M \odot \frac{\mathbf{J}_{\mathrm{ctrl}}}{\mathbf{J}_{\mathrm{ref}}}.
$$

除名义**计阻平坦 $\mathrm{SE}(3)$** 控制律外，[controller.py](../src/towercatch/flight/controller.py) 在外环 $\mathbf{a}_{\mathrm{cmd}}$ 与内环 $\mathbf{M}_b$ 上分别叠加在线估计的集总外扰力 $-\hat{\mathbf{d}}_f / m_{\mathrm{nom}}$ 与扰动力矩 $-\hat{\mathbf{d}}_M$，提供两种受扰补偿模式：

- **几何自适应 $\mathrm{SE}(3)$**（Goodarzi et al. 2015）：沿位置/速度与姿态/角速度复合滑模误差更新自适应估计量（参数 $\boldsymbol{\gamma}_f = [28, 28, 65]^T$、$\boldsymbol{\gamma}_M = [35, 35, 6]^T$、$c_p = 1.2$、$c_R = 1.5$）：
  $$
  \dot{\hat{\mathbf{d}}}_f = \boldsymbol{\gamma}_f^{\mathrm{eff}} \odot \left(\mathbf{e}_v + c_p \mathbf{e}_p\right), \qquad
  \dot{\hat{\mathbf{d}}}_M = \boldsymbol{\gamma}_M^{\mathrm{eff}} \odot \left(\mathbf{e}_\omega + c_R \mathbf{e}_R\right),
  $$
  其中 $\mathbf{e}_p = \tilde{\mathbf{p}} - \mathbf{p}_{\mathrm{ref}}$，$\mathbf{e}_v = \mathbf{v}_{\mathrm{com}} - \mathbf{v}_{\mathrm{ref}}$，并对 $(\hat{\mathbf{d}}_f, \hat{\mathbf{d}}_M)$ 分别施加 $[-45, 45]\text{ N}$ 与 $[-25, 25]\text{ N}\cdot\text{m}$ 限幅防积分饱和。
- **动量扰动观测 $\mathrm{SE}(3)$（Momentum DOB）**（Tomić et al. 2017）：由上一拍限幅后的实际总推力 $f_{\mathrm{act}}$、体力矩 $\mathbf{M}_{\mathrm{act}}$ 与名义动力学模型驱动一阶动量残差观测器（截止频率 $\omega_{of} = 12\text{ rad/s}$、$\omega_{oM} = 18\text{ rad/s}$）：
  $$
  \hat{\mathbf{d}}_f = \omega_{of}\!\left(m_{\mathrm{nom}}\mathbf{v}_{\mathrm{com}} - \int_0^t\!\left(f_{\mathrm{act}}\mathbf{b}_3 - m_{\mathrm{nom}}g\mathbf{e}_3 + \mathbf{F}_{\mathrm{drag,nom}} + \hat{\mathbf{d}}_f\right)\mathrm{d}\tau\right),
  $$
  $$
  \hat{\mathbf{d}}_M = \omega_{oM}\!\left(\mathbf{J}_{\mathrm{nom}}\boldsymbol{\omega} - \int_0^t\!\left(\mathbf{M}_{\mathrm{act}} - \boldsymbol{\omega}\times(\mathbf{J}_{\mathrm{nom}}\boldsymbol{\omega}) + \hat{\mathbf{d}}_M\right)\mathrm{d}\tau\right).
  $$

### 双构型对照评测结果（`dt = 0.001 s`）

运行 `uv run towercatch drone-bench`（默认 `--payload both`，亦可选 `--payload bare-drone` 或 `with-booster`）在 `outputs/drone_benchmarks/` 下生成汇总报告 `summary.md`、子目录 `bare_drone/` 与 `with_booster/` 各自的消融/抗扰对比图 `nominal_ablation.png/.pdf` 与 `disturbed_robustness.png/.pdf`，以及跨构型对比图 **`payload_comparison.png/.pdf`**；再运行 `uv run towercatch record-flight` 可渲染 3D 序列图（`lemniscate_sequence.png`）、受扰 3D 场景图（`disturbed_scene.png`）、跨构型 2×2 三维对比图 **`payload_scene_comparison.png`**、双构型同屏对比视频 **`drone_bench.mp4`** 与静帧 **`preview.png`**。

#### 1. 不带一级箭体 vs 带一级箭体名义消融对比（三维 8 字机动）

| 构型 | 工况 | 位置 RMSE (mm) | 终值误差 (mm) | 最大姿态误差 (°) | 峰值单桨推力 (N) |
| --- | --- | ---: | ---: | ---: | ---: |
| 裸机 `4.0 kg` | `Case_1_Nominal_QuasiStatic`（准静态 SE(3)） | 38.90 | 5.91 | 6.982 | 11.10 |
| 裸机 `4.0 kg` | `Case_2_Nominal_FlatSE3`（无阻平坦 SE(3)） | 23.90 | 1.65 | 0.677 | 10.73 |
| 裸机 `4.0 kg` | `Case_3_Nominal_DragFlatSE3`（计阻平坦 SE(3)） | 0.29 | 0.03 | 0.002 | 10.88 |
| 携箭 `16.0 kg` | `Case_1_Nominal_QuasiStatic`（准静态 SE(3)） | 38.92 | 5.91 | 6.984 | 46.19 |
| 携箭 `16.0 kg` | `Case_2_Nominal_FlatSE3`（无阻平坦 SE(3)） | 23.90 | 1.65 | 0.677 | 44.60 |
| 携箭 `16.0 kg` | `Case_3_Nominal_DragFlatSE3`（计阻平坦 SE(3)） | 0.29 | 0.03 | 0.002 | 44.90 |

得益于惯量归一化内环与质量对齐外环，两组质量与转动惯量跨度近 `20×` 的构型在名义环境下的跟踪精度保持尺度一致（`0.29 mm` RMSE），而裸四旋翼单桨峰值推力仅占 `65 N` 上限的 `~17%`，携带一级箭体后升至 `~69%`。

#### 2. 受扰失配环境鲁棒对比（同时注入时变横风 + 自身总质量 `+15%` 失配）

受扰算例统一施加同一连续时变横风矢量，并令真实总质量偏高 `+15%`（裸四旋翼实际 `4.6 kg` / 未知载荷 `-5.89 N`；携箭实际箭体 `13.8 kg` / 未知载荷 `-17.66 N`）：

| 构型 | 工况 | 位置 RMSE (mm) | 稳态 RMSE (mm) | 终值误差 (mm) | 最大体倾角 (°) | 峰值单桨推力 (N) |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 裸机 `4.0 kg` | `Case_5_Disturbed_DragFlatSE3`（无抗扰补偿） | 256.03 | 251.13 | 342.64 | 15.25 | 16.44 |
| 裸机 `4.0 kg` | `Case_6_Disturbed_AdaptiveSE3`（几何自适应 SE(3)） | 96.38 | 80.37 | 119.40 | 16.26 | 16.79 |
| 裸机 `4.0 kg` | `Case_7_Disturbed_DOB_SE3`（动量扰动观测 SE(3)） | 30.94 | 24.01 | 25.40 | 15.74 | 15.86 |
| 携箭 `16.0 kg` | `Case_5_Disturbed_DragFlatSE3`（无抗扰补偿） | 98.64 | 99.95 | 107.47 | 14.17 | 52.60 |
| 携箭 `16.0 kg` | `Case_6_Disturbed_AdaptiveSE3`（几何自适应 SE(3)） | 39.86 | 33.32 | 26.19 | 14.49 | 52.89 |
| 携箭 `16.0 kg` | `Case_7_Disturbed_DOB_SE3`（动量扰动观测 SE(3)） | 9.85 | 8.77 | 6.56 | 14.41 | 52.30 |

结果清晰揭示了构型差异：**同一横向阵风对 `4.0 kg` 轻质裸机造成的扰动加速度是 `16.0 kg` 携箭组合体的约 `4×`**，无补偿时裸机风漂高达 `256.03 mm`（携箭 `98.64 mm`），**动量扰动观测 $\mathrm{SE}(3)$** 在两构型下均快速辨识出真实质量失配与横风并分别将误差压缩至 `30.94 mm` 与 `9.85 mm`；同时携箭构型下峰值单桨推力达到 `52.30 N`（占 `65 N` 上限 `80.5%`），显式量化了带箭重载时的执行器饱和边界约束。

非名义偏差工况与后续待验证计划见 [04 接触流程风险与验证路线图](04_validation_roadmap.md)。
