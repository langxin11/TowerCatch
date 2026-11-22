# 05 物理理论推导与缩比理论

本文记录早期壳体夹持基线（已归档于 [legacy_shell_clamp/](legacy_shell_clamp/README.md)）的近似动力学与缩比计算；当前主力支脚落轨、四旋翼 $\mathrm{SE}(3)$ 控制与接触力变换方程见 [03 支脚落轨与四旋翼接载动力学模型](03_rail_and_drone_dynamics.md#数学模型与控制方程)。另关于面向全尺寸 SpaceX 原型的 **1:50 Froude 相似缩比映射**及各模型质量口径对照，请参考 [fullscale/02 参数与缩比手册](fullscale/02_parameters_reference.md#4-个人实验室实物复现参数映射表froude-动力学相似律) 与 [fullscale/model_boundaries.md](fullscale/model_boundaries.md)。公式需结合各节假设使用；当前 [CAD 装配](02_cad_assembly.md) 中的接头与轨面结构、薄壳变形和实际缓冲材料尚未包含在这些近似中。

---

## 1. 多体系统动力学方程

整个捕获系统由 **塔架基座**、**左/右驱动抱臂** 和 **空间 6-DOF 自由火箭** 组成。

### 1.1 抱臂转动动力学
每个抱臂简化为绕固定轴转动的单自由度刚体，其运动微分方程为：
\[
(I_{arm} + I_a) \ddot{q}_i + b_a \dot{q}_i + \tau_{ext,i} = \tau_{act,i}, \quad i \in \{\text{left}, \text{right}\}
\]
其中：
- $q_i$：抱臂关节角（遵循 $q > 0$ 为张开的符号约定）；
- $I_{arm}$：抱臂绕回转中心的转动惯量；
- $I_a$：电机转子惯量（MJCF 中由 `armature` 参数指定，本平台设为 $0.02\text{ kg}\cdot\text{m}^2$）；
- $b_a$：关节黏性阻尼系数（MJCF 中 `damping = 1.0`，单位 N·m·s/rad）；
- $\tau_{act,i}$：电机施加的电磁控制力矩，受限于 $[-120, +120]\text{ N}\cdot\text{m}$；
- $\tau_{ext,i}$：外部接触力对转轴产生的反作用力矩。当 pad 与火箭壳体接触时，主法向接触力 $F_{n,i}$ 产生的力矩为：
  \[
  \tau_{contact,i} = \mathbf{a}_i^T (\mathbf{r}_i \times \mathbf{F}_{contact,i})
  \]
  其中 $\mathbf{a}_i$ 是关节正轴，$\mathbf{r}_i$ 从转轴指向接触点；该力矩应放在动力学方程右端，或以相反符号计入左端的 $\tau_{ext,i}$。近似幅值为 $L_{eff} F_{n,i}$，$L_{eff}\approx1.08$ m，符号不能由关节角正负直接确定。

### 1.2 火箭 6-DOF 自由浮动基座动力学
火箭在笛卡尔世界系下的平动与定点转动方程（Newton-Euler 方程）为：
\[
m \ddot{\mathbf{p}} = m \mathbf{g} + \mathbf{T}_{hoist} + \mathbf{F}_{c,left} + \mathbf{F}_{c,right} + \mathbf{F}_{ground}
\]
\[
\mathbf{I}_r \dot{\boldsymbol{\omega}} + \boldsymbol{\omega} \times (\mathbf{I}_r \boldsymbol{\omega}) = \mathbf{r}_{L} \times \mathbf{F}_{c,left} + \mathbf{r}_{R} \times \mathbf{F}_{c,right}
\]
其中：
- $m = 12.0\text{ kg}$ 为火箭替代体质量，$\mathbf{g} = [0, 0, -9.81]^T\text{ m/s}^2$；
- $\mathbf{T}_{hoist} = [0, 0, T_z]^T$ 为起重吊绳或无人机模拟施加的竖向张力；
- $\mathbf{F}_{c,left}, \mathbf{F}_{c,right}$ 分别为左右抱臂接触垫施加的接触合力矢量；
- $\mathbf{r}_L, \mathbf{r}_R$ 为从火箭质心指向两侧接触作用点的矢径；
- $\mathbf{I}_r = \text{diag}(4.05, 4.05, 0.094)\text{ kg}\cdot\text{m}^2$ 为基线采用的近似主转动惯量张量（约对应均匀实心圆柱，不代表 CAD 装配惯量）。

---

## 2. 接触力学与 MuJoCo 求解机理

### 2.1 接触几何与赫兹接触弹性

以下是均匀弹性体、小变形、圆柱与平面的线接触近似，不适用于当前 CAD 中的交叉圆柱点接触，也不能直接描述薄壳与厚软垫。
当曲率半径为 $R = 0.125\text{ m}$ 的火箭圆柱壳体与平面接触垫发生弹性接触时，依据经典 Hertz 线接触理论，单侧接触半宽 $b$ 与接触中心最大压强 $p_0$ 满足：
\[
b = \sqrt{\frac{4 F' R}{\pi E^*}}, \quad p_0 = \frac{2 F'}{\pi b} = \sqrt{\frac{F' E^*}{\pi R}}
\]
其中 $F'$ 为单位长度线载荷，$E^*$ 为综合弹性模量（$\frac{1}{E^*} = \frac{1-\nu_1^2}{E_1} + \frac{1-\nu_2^2}{E_2}$）。

### 2.2 椭圆摩擦锥约束 (Elliptic Friction Cone)
在 MuJoCo 中启用 `cone="elliptic"` 时，切向摩擦力约束为平滑的椭圆锥面，消除了金字塔近似（pyramidal）带来的各向异性奇点：
\[
\left(\frac{f_{tx}}{\mu}\right)^2 + \left(\frac{f_{ty}}{\mu}\right)^2 + \left(\frac{f_{rz}}{\mu_{torsion}}\right)^2 \le f_n^2, \quad f_n \ge 0
\]
摩擦参数依次对应滑动、扭转和滚动项，具体数值以配置与 MJCF 为准。上述简式只示意启用扭转项的锥约束；实际维数由 `condim` 决定。

### 2.3 软接触正则化参数物理内涵 (`solref` & `solimp`)
MuJoCo 不采用纯刚性接触的互补问题，而是通过正规化约束阻抗避免微分包含的不连续振荡：
- **`solref = [timeconst, dampratio]`**：指定接触约束的恢复特性。时间常数 $\tau = \text{timeconst}$，阻尼比 $\zeta = \text{dampratio}$。等效接触刚度 $k$ 和阻尼 $c$ 为：
  \[
  k = \frac{1}{\tau^2 \zeta^2}, \quad c = \frac{2}{\tau}
  \]
  这些是简化的归一化恢复系数，不是材料的 N/m 刚度或 N·s/m 阻尼；实际约束响应还取决于阻抗和系统动力学。正值时间常数格式通常应令时间常数不小于两倍时间步长；相关钳位行为取决于求解器设置。

- **`solimp = [dmin, dmax, width, midpoint, power]`**：定义约束阻抗随穿透深度的平滑过渡曲线，防止发生接触突变时数值力脉冲过大。

---

## 3. 摩擦承载条件与安全边界推导

在现有简化模型中，两臂仅从侧面夹紧圆柱壳体（无托底、无承力接头台阶）。火箭在竖直方向的静力平衡完全依赖接触界面的静摩擦力。

### 3.1 理想对称静态承载判据
设每侧法向正压力为 $N$，静摩擦系数为 $\mu$。双侧接触的总竖向静摩擦承载上限为：
\[
F_{friction,max} = 2 \mu N
\]
要使吊绳张力完全卸载为零（$T_{hoist} = 0$）且火箭不下沉，必须满足静态平衡条件：
\[
2 \mu N \ge m g \implies N \ge \frac{m g}{2 \mu}
\]
代入基准参数（$m = 12.0\text{ kg}$，$g = 9.81\text{ m/s}^2$，$\mu = 0.80$）：
\[
N_{min} = \frac{12.0 \times 9.81}{2 \times 0.80} = 73.58\text{ N}
\]

### 3.2 动态加速度与偏心修正（安全系数 $SF$）
在实际工程中，受进近残余垂直速度冲击、减速动载、接触垫压缩不对称以及风阻扰动影响，竖向等效惯性力为 $m(g + \ddot{z})$。定义设计安全系数 $SF \ge 1.5$：
\[
N_{req} \ge SF \cdot \frac{m (g + a_{z,max})}{2 \mu}
\]
在基准 $SF = 1.5$、$a_{z,max} \approx 0$ 下，单侧法向夹紧力至少需要：
\[
N_{req} = 1.5 \times 73.58\text{ N} \approx 110.4\text{ N}
\]
而根据抱臂驱动几何，直驱电机峰值力矩 $\tau_{max} = 120\text{ N}\cdot\text{m}$，力臂 $L = 1.08\text{ m}$，电机满力矩能够提供的理论最大正压力为：
\[
N_{motor,max} = \frac{\tau_{max}}{L} = \frac{120.0}{1.08} = 111.1\text{ N}
\]
按上述静态近似，峰值力矩对应承载比约 1.51，接近示例安全系数 1.5，几乎没有动载裕量；峰值力矩也不能视作可长期保持的额定值。这是本台架研究接头与轨面承重的理由，不能据此推断真实回收系统的设计依据。

---

## 4. 主动导纳柔顺控制理论

为防止两臂高速闭合时刚性撞击火箭壳体造成结构损坏或反弹脱开，采用基于力测量的二阶导纳外环控制器。

```
              ┌───────────────────────────┐
  F_des ──(+)─┤  Admittance Filter        ├── δq ──(+)──> Position/Torque Servo
           │  │  M_d δ'' + B_d δ' + K_d δ │         │
  F_meas ──(─)┘  = F_meas - F_des         │         │
              └───────────────────────────┘       q_traj
```

### 4.1 导纳动态方程
定义名义期望轨迹为 $q_{ref}(t)$，修正后的位置指令为 $q_{cmd}(t) = q_{ref}(t) + \delta q(t)$。导纳动态方程在末端线位移空间定义为：
\[
M_d \ddot{\delta} + B_d \dot{\delta} + K_d \delta = F_{meas} - F_{des}(t)
\]
其中：
- $M_d$：虚拟质量（基准取 $5.0\text{ kg}$）；
- $B_d$：虚拟阻尼（基准取 $100.0\text{ N}\cdot\text{s/m}$）；
- $K_d$：虚拟刚度（基准取 $0.0\text{ N/m}$）；
- $F_{meas}$：两侧接触垫测得的法向接触力（通过 MuJoCo Touch 传感器或接触力解算获取）；
- $F_{des}(t)$：期望平稳夹紧力指令（以 $t_{ramp} = 0.5\text{ s}$ 线性上升至 $60.0\text{ N}$）。

### 4.2 为什么取 $K_d = 0$（纯积分无静差跟踪）
若 $K_d > 0$，在稳态（$\ddot{\delta} = \dot{\delta} = 0$）下有：
\[
K_d \delta_{ss} = F_{meas} - F_{des} \implies F_{meas} = F_{des} + K_d \delta_{ss}
\]
由于稳态位移 $\delta_{ss}$ 决定于火箭位置偏差，存在固定的力跟踪静差。
当设置 $K_d = 0$ 时，方程在稳态变为：
\[
B_d \dot{\delta} = F_{meas} - F_{des}
\]
只有当 $F_{meas} = F_{des}$ 时位移修正速度才归零，等价于一个纯积分力调节器，在闭环稳定、接触持续且限幅未激活时可实现零稳态力误差。

### 4.3 关节力矩伺服与限幅
经力臂 $L$ 映射到关节角增量 $\delta q = \delta / L$，底层 PD 伺服跟踪输出驱动力矩：
\[
\tau = k_p (q_{cmd} - q) - k_d \dot{q}
\]
经安全层处理：
1. 关节物理行程限幅：$q \in [-0.15, 0.65]\text{ rad}$；
2. 驱动力矩限幅：$\tau = \text{clip}(\tau, -\tau_{lim}, \tau_{lim})$；
3. 超载脱扣保护：若 $F_{meas} > F_{trip} = 200\text{ N}$，立即触发安全闩锁并向外退让张开。

---

## 5. 相似准则与动力学缩比理论 (Scaling Laws)

若希望比较不同尺寸下以重力和惯性为主的运动，可使用 Froude 相似准则；这不能同时保证材料、接触应力、柔度和执行器动力学相似。

### 5.1 缩比关系

定义长度比 λ=L模型/L原型，同一重力场下保持 `Fr=v/√(gL)` 得到速度比和时间比均为 √λ，加速度比为 1。只有进一步假设密度相同、几何相似，才能得到下表其余关系。

| 物理量 | 缩比 | λ=1/36 时 |
| --- | --- | --- |
| 长度 | λ | 1/36 |
| 时间、速度 | √λ | 1/6 |
| 加速度 | 1 | 1 |
| 质量、重力载荷 | λ³ | 1/46656 |
| 力矩 | λ⁴ | 1/1679616 |
| 应力（同类受力几何） | λ | 1/36 |

### 5.2 本台架的适用范围

早期计算以 9 m 与 0.25 m 的直径比得到 λ=1/36，以假设的 200 t 原型质量换算出约 4.29 kg。当前替代体质量为 12 kg，已不满足这一等密度质量缩比；该原型质量仅是计算示例，未作为真实捕获工况核实。

在相似运动假设下，原型 1.2 s 的过程对应模型 0.2 s，原型 1 m/s 对应模型约 0.167 m/s；这些是换算示例，不是实测下降或缓冲指标。要复现相同的无量纲控制延迟，模型的时间响应需相应缩短。

不能仅凭 Froude 比例指定缓冲垫硬度。材料选择需联合测量压缩曲线、应变率依赖、摩擦、滞后和允许行程，验证实际接触行为。
