# 阶段一：SpaceX Mechazilla 全尺寸深度调研与 6-DOF 凸优化仿真（`fullscale`）

本子域系统拆解了 SpaceX 星舰发射与捕获塔（**OLIT / Mechazilla**）用双机械臂（**Chopsticks**）半空捕获 **Super Heavy 超重型助推器**与 **Starship 轨道级上面级**的机械结构、核心工程参数与历次试飞复盘（调研档案截至 2026 年 11 月 Flight 15），并提供**全尺寸 6-DOF 自由体凸优化回收制导（LCvx + SCvx）+ MuJoCo 4.0 双挂耳缓冲接触仿真**完整闭环。

在 `TowerCatch` 整体路线中，本模块构成**阶段一（全尺寸原型机理与 6-DOF 凸优化仿真）**，直接承接并指导**阶段二（桌面级缩比验证机：四旋翼无人机 + 一级火箭助推器 + 塔架抱臂 CAD 与落轨接载，见 [项目主文档索引](../README.md)）**。

> **裁剪说明**：本仓聚焦 3D 6-DOF 主线，未并入原 Drive 参考项目中的独立平面 3-DOF 代码（`sim/`）与静态输出图；所有 6-DOF 仿真与图表均可在本地通过统一 CLI 一键复现到 `outputs/fullscale/sixdof/`（不纳入 Git 追踪）。完整溯源记录见 [provenance.md](../../references/spacex-mechazilla/provenance.md)。

---

## 文档与代码导航

| 类别 | 路径 | 内容 |
| --- | --- | --- |
| 实现原理 | [01 实现原理深度拆解](01_implementation_architecture.md) | 挂耳承重机理、V1 液压长臂 vs V2 机电短臂、多级缓冲滑轨、GNC 闭环与外海零信任放弃逻辑 |
| 参数与缩比 | [02 核心工程参数与相似缩比手册](02_parameters_reference.md) | 公开实测 vs 工程推算参数表、缓冲刚度阻尼反推与 **1:50 Froude 相似缩比映射表** |
| 试飞复盘 | [03 试飞演进与七大工程难题](03_flight_history_and_issues.md) | Flight 4–15 复盘、七大真实工程问题与缩比复现四条避坑建议 |
| 算法与仿真 | [04 6-DOF 凸优化与 MuJoCo 4.0 指南](04_6dof_convex_mujoco_guide.md) | LCvx + 14 维 SCvx 公式、MuJoCo 接触建模、程序化 PBR/STL 视觉资产与开源社区 3D 模型许可表 |
| 口径边界 | [模型口径与边界说明](model_boundaries.md) | 显式对照全尺寸算例、1:50 Froude 映射、桌面级 12 kg CAD 与早期 1:36 缩比示例差异 |
| 核心源码 | [`src/towercatch/fullscale/`](../../src/towercatch/fullscale/__init__.py) | `guidance.py`（LCvx+SCvx）、`catch.py`（MuJoCo 6-DOF 接触）、`render.py`、`plot.py`、`pipeline.py`、`resources.py`、`visual_assets.py` |
| 场景资产 | [`simulation/mjcf/fullscale/`](../../simulation/mjcf/fullscale/mechazilla_scene.xml) | 146 m 开放式桁架 OLIT + 72.3 m 助推器 MJCF、2 个水密 STL 网格与 6 张 PBR 贴图 |

---

## 仿真建模揭示的四个硬核物理洞察

在第一性原理动力学、6-DOF 凸优化与 MuJoCo 4.0 三维接触仿真中，直接复现出四个与 SpaceX 试飞高度吻合的工程现象（各基准实测值与自动化测试放行门限的口径区别见 [model_boundaries.md](model_boundaries.md)）：

1. **为什么 Block 3（Raptor 3）助推器末段必须从 `3 台` 进一步关停到 `2 台`（`5 → 3 → 2`）？**
   - 单台 Raptor 2 海平面推力约 `2.26 MN`，3 台节流至 40% 总推力为 `2.71 MN`，略小于约 `280 t` 助推器重力（`2.75 MN`），因此 Block 1/2 可以靠 3 台猛禽微速下沉入臂。
   - 但升级到 Raptor 3（单台 `2.69 MN`）后，即使 3 台全部节流到 40% 下限，总推力仍高达 **`3.23 MN > 2.82 MN`**（最低推重比 `TWR = 1.14 > 1.0`）！如果死守 3 台不关机，助推器减速到零速后会直接**反向复飞窜上天**——这从物理上直接解释了为何 Block 3 末段需要 **`3 → 2` 台阶梯关机**。
2. **72 米巨型箭体的俯仰角加速度饱和（PIO 自激振荡陷阱）**
   - 捕获态俯仰转动惯量高达 $I_{yy} \approx 1.12 \times 10^8\text{ kg}\cdot\text{m}^2$。即使中心猛禽打满 $\pm 15^\circ$ 极限摆角，最大物理角加速度也仅有 **`0.19 rad/s²`（约 `11°/s²`）**。若照搬小型无人机的高增益线性 PD 姿态环，TVC 会瞬间打满限幅并引发剧烈发散摆振。
3. **6-DOF 序列凸优化（SCvx）的高精度收敛与极小燃耗代价**
   - 以 3-DOF 无损凸化（LCvx）提供燃料最优终端时间 $t_f^*$ 与初值后，14 维 6-DOF 自由体 SCvx 仅需 3~5 次迭代即可将非线性动力学残差收敛至 $10^{-5}$ 量级，标称算例开环非线性 RK4 推演终端误差达 **毫米级位置误差（参考基准 ~`2.43 mm`）、$<0.01^\circ$ 姿态误差**，且全姿态+$\pm 15^\circ$ TVC 锥约束相比理想 LCvx 理论下界仅多耗约 **`1.8%~2.0%`** 推进剂。
4. **MuJoCo 4.0 真实 3D 挂耳-滑轨接触验证：长行程临界阻尼滑轨将冲击过载压低至约 `1.1g`**
   - 在三维沿海横风阵风下，两根实体挂耳先后触碰左右弹簧阻尼滑轨并触发双侧 `180 kN` 载荷确认关机；中部液压缸+氮气减振器平滑下沉约 `0.60~0.86 m`（$< 0.95\text{ m}$ 极限行程），自然纠偏滚转与晃动，零反弹、零刮蹭箭体（参考标称算例峰值过载约 `1.14g`）。

---

## 快速运行指南（统一 `TowerCatch` CLI）

```powershell
# 1. 同步核心 + 全尺寸凸优化 + 媒体依赖
uv sync --locked --extra fullscale --extra media

# 2. 运行 6-DOF 凸优化 + MuJoCo 4.0 接触仿真（默认无渲染，结果写入 outputs/fullscale/sixdof/）
uv run towercatch fullscale-6dof

# 3. 从保存结果导出 IEEE 跨双栏与中文学位论文矢量 PDF / 600 DPI PNG
uv run towercatch fullscale-plot --preset both

# 4. 从保存轨迹离线渲染四阶段三维分镜图与多机位 GIF
uv run towercatch record-fullscale --require-render

# 5. 运行全尺寸自动化测试
uv run --locked --extra fullscale --extra media pytest -v tests/fullscale
```

---

## 从全尺寸仿真到桌面级实物复现的三步演进路线

1. **阶段一（全尺寸 6-DOF 动力学与凸优化，已落地 `src/towercatch/fullscale/`）**：
   - 在 MuJoCo 4.0 中验证 6-DOF 自由体 LCvx/SCvx 动力下降制导、三维沿海横风下的 $\mathrm{SE}(3)/\mathrm{SO}(3)$ 跟踪，以及双挂耳触碰缓冲滑轨的防脱钩与关机吸能特性。
2. **阶段二（桌面/台架级缩比验证机，已落地 `cad/`、`src/towercatch/flight/`、`src/towercatch/rail/`）**：
   - 参考 [02 参数与缩比手册](02_parameters_reference.md#4-个人实验室实物复现参数映射表froude-动力学相似律) 与 [02 一级助推器 CAD 装配](../02_cad_assembly.md)：搭建参数化塔架 + 包塔滑架 + 双抱臂 + 承力支脚落轨结构；先用吊绳释放验证双支脚对称落轨与测力滤波，再用**四旋翼无人机固连一级火箭助推器**验证三维进近、双臂闭合、落座与推力平滑卸载（或按 1:50 路线搭建龙门架 + 约 `2.3 kg` 释放台架 + 双目视觉 + `20 mm` 缓冲导轨）。
3. **阶段三（缩比自主飞行器闭环悬停入臂）**：
   - 在桌面级四旋翼携箭验证机或 1:50 涵道风扇（90mm/105mm 6S EDF，高 `1.44 m`、质量 `2.3 kg`）上完成感知-制导-双臂协同的完整空中无腿塔架回收闭环。
