# SpaceX “筷子夹火箭”核心工程参数与相似缩比手册

> **数据标注说明**：SpaceX 并未开源全部内部图纸，下表严格区分 **`[官方/公开实测]`**（来自 SpaceX 官方发布、FAA 环评文件、实飞遥测及现场测绘）与 **`[工程推算]`**（基于刚体动力学、冲击能量守恒与已知质量的工程反推值），便于直接用于全尺寸仿真建模或缩比样机设计。  
> **与桌面级验证机口径对照**：本文第 4 节给出的是 `1:50` 涵道风扇（EDF）Froude 概念缩比路线，与本仓既有 `docs/05`（早期 `1:36` 示例）和当前桌面级 CAD 演示模型（`12 kg` 箭体 + `4 kg` 四旋翼）属于不同设计口径，详见 [全尺寸与缩比模型边界说明](model_boundaries.md)、[05 物理理论推导与缩比理论](../05_theory_and_scaling.md) 与 [06 实体台架设计参考](../06_hardware_bench_spec.md)。

---

## 1. 箭体与推进系统核心参数（Super Heavy & Ship）

| 参数项 | 符号 | Super Heavy (Block 1/2) | Super Heavy (Block 3) | Starship 上面级 (Block 3) | 数据来源类型 |
| :--- | :---: | :--- | :--- | :--- | :---: |
| 箭体高度 | $H$ | $71.0\text{ m}$ | $72.3\text{ m}$ | $\approx 52.1\text{ m}$ (171 ft) | `[官方/公开实测]` |
| 箭体直径 | $D$ | $9.0\text{ m}$ | $9.0\text{ m}$ | $9.0\text{ m}$ | `[官方/公开实测]` |
| 结构干重（空重） | $m_{\text{dry}}$ | $\approx 250 \sim 275\text{ t}$ | $\approx 260 \sim 285\text{ t}$ | $\approx 105 \sim 125\text{ t}$ | `[官方/公开实测]` |
| 捕获时刻总质量（含余油/气） | $m_{\text{catch}}$ | $\approx 275 \sim 305\text{ t}$ | $\approx 285 \sim 315\text{ t}$ | $\approx 115 \sim 135\text{ t}$ | `[工程推算]` |
| 起飞推进剂质量 | $m_{\text{prop}}$ | $3,400\text{ t}$ | $3,650\text{ t}$ | $\approx 1,500 \sim 1,600\text{ t}$ | `[官方/公开实测]` |
| 着陆点火前剩余推进剂 | $m_{\text{land\_prop}}$ | $\approx 80 \sim 110\text{ t}$ | $\approx 90 \sim 120\text{ t}$ | $\approx 25 \sim 35\text{ t}$ | `[工程推算]` |
| 发动机型号与总台数 | — | $33 \times$ Raptor 2 | $33 \times$ Raptor 3 | $3 \times$ SL + $3 \times$ RVac | `[官方/公开实测]` |
| 单台海平面最大推力 | $F_{\text{max,1}}$ | $\approx 2.26\text{ MN}$ (230 tf) | $\approx 2.69 \sim 2.75\text{ MN}$ (280 tf) | $\approx 2.69\text{ MN}$ (SL) | `[官方/公开实测]` |
| 单台发动机深度节流下限 | $\eta_{\min}$ | $\approx 40\% \sim 50\%$ | $\approx 40\% \sim 50\%$ | $\approx 40\% \sim 50\%$ | `[公开实测/推算]` |
| 着陆段点火发动机序列 | — | $13 \rightarrow 5 \rightarrow 3$ 台 | $13 \rightarrow 5 \rightarrow 3$ 台 | $3 \rightarrow 2 \rightarrow 1$ 台 | `[官方/公开实测]` |
| 末段对准最小总推力 | $T_{\min}$ | $\approx 2.7 \sim 3.4\text{ MN}$ (3台) | $\approx 3.2 \sim 4.0\text{ MN}$ (3台) | $\approx 1.1 \sim 1.35\text{ MN}$ (1台) | `[工程推算]` |
| 末段可实现最低推重比 | $\text{TWR}_{\min}$ | $\approx 0.95 \sim 1.15$（具备准悬停能力） | $\approx 1.0 \sim 1.2$ | $\approx 0.9 \sim 1.1$ | `[工程推算]` |
| 推力矢量（电动 TVC）最大摆角 | $\delta_{\max}$ | $\pm 15^\circ$ | $\pm 15^\circ$ | $\pm 15^\circ$ | `[官方/公开实测]` |
| 挂耳（Catch Pins）距底部高度 | $z_{\text{pin}}$ | $\approx 62 \sim 64\text{ m}$（前封头/栅格舵下方） | $\approx 63 \sim 65\text{ m}$ | $\approx 36 \sim 39\text{ m}$（前襟翼下方） | `[公开测绘推算]` |
| 捕获状态俯仰转动惯量 | $I_{yy}$ | $\approx 1.05 \times 10^8\text{ kg}\cdot\text{m}^2$ | $\approx 1.15 \times 10^8\text{ kg}\cdot\text{m}^2$ | $\approx 2.4 \times 10^7\text{ kg}\cdot\text{m}^2$ | `[工程推算]` |

---

## 2. Mechazilla 塔架与双机械臂（Chopsticks）参数

| 参数项 | 符号 | V1 机械臂 (Pad A / OLIT-1) | V2 机械臂 (Pad B / OLIT-3 & LC-39A) | 数据来源类型 |
| :--- | :---: | :--- | :--- | :---: |
| 发射捕获塔总高 | $H_{\text{tower}}$ | $\approx 146\text{ m}$ (480 ft) | $\approx 146\text{ m}$ | `[官方/公开实测]` |
| 单根机械臂总长 | $L_{\text{arm}}$ | $\approx 36\text{ m}$ | $\approx 25 \sim 28\text{ m}$（缩短型） | `[公开测绘]` |
| 单根机械臂结构高度 | $h_{\text{arm}}$ | $\approx 5.5\text{ m}$ (18 ft) | $\approx 5.0 \sim 5.5\text{ m}$ | `[公开实测]` |
| 单臂结构质量（含滑轨机构） | $m_{\text{arm}}$ | $\approx 90 \sim 130\text{ t}$ | $\approx 65 \sim 90\text{ t}$ | `[工程推算]` |
| 捕获待命张角（全宽开口） | $\Delta\phi_{\text{open}}$ | 约 $50^\circ \sim 70^\circ$（前端开口 $> 22\text{ m}$） | 约 $50^\circ \sim 70^\circ$ | `[公开视频测绘]` |
| 开合主驱动执行器 | — | 大推力液压油缸（Hydraulic） | 多冗余机电伺服推杆（Electromechanical） | `[公开实测]` |
| 最大闭合角速度 | $\dot{\phi}_{\max}$ | $\approx 5^\circ/\text{s} \sim 8^\circ/\text{s}$ | $\approx 8^\circ/\text{s} \sim 12^\circ/\text{s}$ | `[公开视频测算]` |
| 捕获合拢时挂耳处线速度 | $v_{\text{tip}}$ | $\approx 2.0 \sim 3.5\text{ m/s}$ | $\approx 2.5 \sim 4.5\text{ m/s}$ | `[公开视频测算]` |
| 合拢后箭筒与滑轨单侧间隙 | $c_{\text{gap}}$ | $\approx 0.15 \sim 0.30\text{ m}$（挂耳外伸约 $0.45 \sim 0.6\text{ m}$） | $\approx 0.15 \sim 0.25\text{ m}$ | `[公开视频测算]` |
| 缓冲滑轨最大垂直下沉行程 | $s_{\max}$ | $\approx 0.75 \sim 1.0\text{ m}$（实测约近 $1\text{ m}$） | $\approx 0.75 \sim 1.0\text{ m}$ | `[公开视频测算]` |
| 接触瞬间允许最大下沉速度 | $v_{z,\text{touch}}$ | $1.0 \sim 2.5\text{ m/s}$（标称 $\approx 1.2 \sim 1.8\text{ m/s}$） | $0.8 \sim 2.2\text{ m/s}$ | `[工程推算]` |
| 接触瞬间允许最大水平残余速度 | $|v_{x,\text{touch}}|$ | $< 0.4\text{ m/s}$ | $< 0.4\text{ m/s}$ | `[工程推算]` |
| 接触瞬间允许最大箭体倾角 | $|\theta_{\text{touch}}|$ | $< 2.0^\circ \sim 3.0^\circ$ | $< 2.0^\circ$ | `[工程推算]` |

---

## 3. 缓冲滑轨刚度与阻尼动力学反推（用于仿真建模）

当质量为 $m = 285,000\text{ kg}$ 的助推器以垂直下沉速度 $v_0 = 1.6\text{ m/s}$ 挂上左右两根滑轨，同时猛禽发动机在 $\tau_{\text{cutoff}} \approx 0.15\text{ s}$ 内迅速衰减关机时，双臂滑轨需要完成两件事：
1. **静态承重**：稳态下沉量 $s_{\text{eq}}$ 不宜耗尽全部行程（一般取总行程 $s_{\max} \approx 0.95\text{ m}$ 的 $55\% \sim 65\%$，即 $s_{\text{eq}} \approx 0.55\text{ m}$，并由氮气蓄能器提供预载力 $F_{\text{preload}}$）。
2. **动态吸能无反弹**：在剩余行程内平滑吸收初始下沉动能 $\frac{1}{2} m v_0^2 \approx 365\text{ kJ}$ 以及下沉势能 $m g s_{\max} \approx 2.65\text{ MJ}$（注意势能项远大于初速动能项！）。

因此双臂并联等效弹簧-液压阻尼模型参数可设定为：
- **氮气弹簧预载力** $F_{\text{preload}} \approx 1.0\text{ MN}$（高于此阈值后滑轨开始压缩下沉，避免轻触误动作）
- **双臂总等效刚度** $k_{\text{total}}$：
  $$k_{\text{total}} = \frac{m g - F_{\text{preload}}}{s_{\text{eq}}} \approx \frac{2.80\times 10^6 - 1.0\times 10^6}{0.55} \approx 3.27 \times 10^6\text{ N/m}$$
- **双臂总等效粘性阻尼系数** $c_{\text{total}}$（取阻尼比 $\zeta = 0.85$ 以抑制反弹）：
  $$c_{\text{total}} = 2 \zeta \sqrt{m k_{\text{total}}} \approx 2 \times 0.85 \times \sqrt{2.85\times 10^5 \times 3.27\times 10^6} \approx 1.64 \times 10^6\text{ N}\cdot\text{s/m}$$
- **峰值总承重载荷** $F_{\text{peak}}$：约 $4.2 \sim 5.0\text{ MN}$（对应单侧挂耳峰值载荷约 **210 ~ 250 吨力**，轴向峰值过载仅约 **$1.5g \sim 1.75g$**，远低于结构破坏极限）。

> 注：6-DOF MuJoCo 模型（见 [04 6-DOF 凸优化与接触仿真指南](04_6dof_convex_mujoco_guide.md)）采用单侧 $k = 1.65\times 10^6\text{ N/m}$、预载位移 `springref="0.273"`（双侧合计约 $0.9009\text{ MN}$），与本节理论估算的 $1.0\text{ MN}$ 存在少量离散化与算例参数差异，详见 [model_boundaries.md](model_boundaries.md)。

---

## 4. 个人/实验室实物复现参数映射表（Froude 动力学相似律）

如果想在实验室里用**涵道风扇（EDF）垂直起降火箭模型 + 双伺服机械臂塔架**做一个物理行为与真箭同构的缩比样机，重力场 $g = 9.81\text{ m/s}^2$ 无法缩放，因此必须遵循 **弗劳德数相似准则（Froude Scaling, $\text{Fr} = v / \sqrt{g L} = \text{const}$）**。

取几何缩比 **$\lambda = 1:50 = 0.02$**：

| 物理量 | 相似换算关系 | SpaceX 全尺寸 (1:1) | 实验室 1:50 缩比样机指标 | 硬件实现建议 |
| :--- | :---: | :--- | :--- | :--- |
| **箭体高度** $H$ | $\lambda$ | $72.0\text{ m}$ | **$1.44\text{ m}$** | 碳纤维管主梁 + 轻质薄壁蒙皮 |
| **箭体直径** $D$ | $\lambda$ | $9.0\text{ m}$ | **$0.18\text{ m}$ (180 mm)** | 适配 90mm / 120mm 高推力涵道风扇 |
| **单臂长度** $L_{\text{arm}}$ | $\lambda$ | $27.0\text{ m}$ (V2) | **$0.54\text{ m}$ (540 mm)** | 2020 铝型材或碳板双连杆桁架 |
| **时间尺度** $t$ | $\sqrt{\lambda} \approx 0.1414$ | $10.0\text{ s}$ 末段对准 | **$1.41\text{ s}$**（节奏快 7 倍！） | 飞控与视觉闭环频率需 $\ge 100 \sim 200\text{ Hz}$ |
| **接触下沉速度** $v_z$ | $\sqrt{\lambda} \approx 0.1414$ | $1.6\text{ m/s}$ | **$0.23\text{ m/s}$** | 超声波/ToF 激光测高 + 光流/动捕 |
| **横向对准容差** $\Delta x$ | $\lambda \sim 2\lambda$ | $\pm 0.20\text{ m}$ | **$\pm 4 \sim 10\text{ mm}$** | 塔架双目 AprilTag / OptiTrack 动捕引导 |
| **缓冲滑轨行程** $s_{\max}$ | $\lambda$ | $0.85\text{ m}$ | **$17 \sim 25\text{ mm}$** | 直线导轨滑块 + 模型车油压减振器 |
| **箭体捕获质量** $m$ | 实用配重调整 | $285,000\text{ kg}$ | **$2.2 \sim 3.5\text{ kg}$**（含 6S 锂电） | 严格 $\lambda^3$ 仅 $2.28\text{ kg}$，与 90/120mm EDF 完美匹配！ |
| **矢量喷口摆角** $\delta_{\max}$ | $1:1$ | $\pm 15^\circ$ | **$\pm 15^\circ$** | 双轴万向节数字舵机驱动涵道尾喷管 |
| **机械臂最大角速度** $\dot{\phi}_{\max}$ | $1/\sqrt{\lambda} \approx 7.07$ | $10^\circ/\text{s}$ | **$70^\circ/\text{s} \sim 90^\circ/\text{s}$** | 准直驱行星关节电机（如达妙/宇树/小米电机） |

> **关键工程发现**：按 $\lambda = 1/50$ 严格计算质量缩比 $m_{\text{scale}} = 285000 \times (1/50)^3 = \mathbf{2.28\text{ kg}}$，恰好就是一台 90mm~105mm 6S 涵道风扇垂直起降实验箭的黄金起飞重量！这意味着 **1:50 是地球重力场下既不超重、气动与惯性比例又高度吻合真箭的“黄金缩比点”**。
