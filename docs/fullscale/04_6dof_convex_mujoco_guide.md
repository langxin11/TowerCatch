# 6-DOF 火箭自由体凸优化制导（LCvx + SCvx）与 MuJoCo 4.0 接触仿真指南

本文档记录本仓 `src/towercatch/fullscale/` 模块的数学建模、MuJoCo 4.0 物理接触引擎设计、`uv` 可选依赖分层管理，以及结合 [`towercatch._maniplot`](../../src/towercatch/_maniplot.py)（优先桥接本地 [`langxin11/maniplot`](https://github.com/langxin11/maniplot)，缺省自动回退至兼容实现）的出版级绘图流程。

---

## 1. 两阶段凸优化轨迹求解架构（[`src/towercatch/fullscale/guidance.py`](../../src/towercatch/fullscale/guidance.py)）

SpaceX 猎鹰 9 号与星舰末端动力着陆制导的数学基石源自 **无损凸化（Lossless Convexification, LCvx，Açıkmeşe & Ploen 2007）** 与 **序列凸化（Successive Convexification, SCvx，Szmuk & Açıkmeşe 2018）**。本模块完整实现了两阶段求解管线，求解器采用现代高精度二阶锥内点法求解器 **Clarabel**（通过 `cvxpy` 调用）：

### 阶段一：3-DOF 自由终端时间无损凸化（LCvx SOCP，用作 6-DOF 热启动初值）
- 状态变量：位置 $\mathbf{r} \in \mathbb{R}^3$、速度 $\mathbf{v} \in \mathbb{R}^3$、对数质量 $z = \ln m$
- 控制变量：比推力 $\mathbf{u} = \mathbf{T}/m \in \mathbb{R}^3$、松弛变量 $\sigma = \Gamma/m$
- 无损松弛二阶锥约束：$\|\mathbf{u}_k\|_2 \le \sigma_k$，并附加最大倾角锥 $u_{z,k} \ge \sigma_k \cos\theta_{\max}$ 与发射塔防撞禁飞面 $x_k \ge -4.5\text{ m}$。
- 通过粗网格扫描 + 黄金分割搜索对终端时间 $t_f$ 寻优，获得**三维燃料最优下界**与平滑初值轨迹。

### 阶段二：14 维 6-DOF 自由刚体序列凸化（SCvx SOCP）
- 14 维完整状态（无量纲缩放至 $\mathcal{O}(1)$ 以保障内点法条件数）：
  $$\mathbf{x} = \begin{bmatrix} m & \mathbf{r}_I^T & \mathbf{v}_I^T & \mathbf{q}_{IB}^T & \boldsymbol{\omega}_B^T \end{bmatrix}^T \in \mathbb{R}^{14}$$
- 4 维本体推力与滚转控制：$\mathbf{u} = [T_{Bx},\ T_{By},\ T_{Bz},\ \tau_{z,\text{rcs}}]^T$
- 真实刚体动力学与关键凸约束：
  1. **推力矢量（TVC）摆角锥二阶锥约束**：$\sqrt{T_{Bx}^2 + T_{By}^2} \le T_{Bz} \tan(15^\circ)$
  2. **四元数精确凸倾角约束**：$q_x^2 + q_y^2 \le \frac{1 - \cos\theta_{\max}}{2}$
  3. **一阶保持（FOH）批量矢量化 RK4 线性化**：一次性对全部时间步和状态/控制扰动做 NumPy 矩阵并行 RK4，单次 SCvx 迭代耗时仅 **~0.75 s**
  4. **精确 $L_1$ 虚拟控制罚项 + 自适应信赖域**：通常 3~5 次迭代即将非线性动力学残差压至 $10^{-5}$ 量级，开环非线性 RK4 推演位置误差达到**毫米级**、姿态误差 **$< 0.01^\circ$**。

---

## 2. MuJoCo 4.0 三维接触动力学建模（[`simulation/mjcf/fullscale/mechazilla_scene.xml`](../../simulation/mjcf/fullscale/mechazilla_scene.xml) & [`catch.py`](../../src/towercatch/fullscale/catch.py)）

- **真实 6-DOF 自由体助推器**：`<freejoint name="booster_free"/>`，显式配置 72.3 m 不锈钢箭体的质量与主惯量张量 $\text{diag}(1.12\times 10^8,\ 1.12\times 10^8,\ 5.6\times 10^6)\text{ kg}\cdot\text{m}^2$，在 $+Y_B / -Y_B$ 轴高 $z_{\text{pin}} = +37.5\text{ m}$（相对质心）处建有两根实体圆柱挂耳（`pin_left`、`pin_right`）。
- **铰接双机械臂 + 实体弹簧阻尼缓冲滑轨**：
  - 左右机械臂通过 `arm_left_hinge` / `arm_right_hinge` 伺服铰接在 146 m OLIT 塔架滑车上，进场时张开形成宽 $>22\text{ m}$ 的 V 形漏斗，下降段按 Pad B V2 机电执行器速率平滑合拢至单侧 `22 cm` 箭筒净空。
  - 滑轨通过竖向滑动副 `rail_left_slide` / `rail_right_slide`（行程 `range="-0.95 0.0"`，单侧刚度 $k=1.65\times 10^6\text{ N/m}$、阻尼 $c=8.25\times 10^5\text{ N}\cdot\text{s/m}$、预载位移 `springref="0.273"` 对应约 `0.90 MN` 双侧氮气蓄能预载）实现真实三维接触吸能。
- **几何 $\mathrm{SE}(3)/\mathrm{SO}(3)$ 闭环跟踪 + 实时接触关机**：
  - 在 3D 沿海横风、阵风脉冲、`45 ms` 电动 TVC 滞后与初始位置散布干扰下，以 SCvx 6-DOF 解作为精确前馈，叠加 $\mathrm{SO}(3)$ 几何姿态与增量倾角位置反馈。
  - 每步调用 `mujoco.mj_contactForce` 独立监测左右挂耳对左右滑轨的真实三维法向接触力，仅当**双侧挂耳均超过 `180 kN` 载荷阈值**时触发猛禽平缓关机（$\tau = 0.14\text{ s}$），随后由 MuJoCo 完成纯被动阻尼缓冲稳态过程。

---

## 3. `uv` 可选依赖与统一 CLI 工作流

在统一后的 `TowerCatch` 仓库中，凸优化求解器（`cvxpy`、`clarabel`）和 GIF 媒体编码（`imageio`）以可选依赖分组（`[fullscale]`、`[media]`）管理，不影响核心缩比验证环境；绘图统一走 [`src/towercatch/_maniplot.py`](../../src/towercatch/_maniplot.py)（优先加载本地 `maniplot`，无外部安装时自动回退至兼容实现）：

```powershell
# 1. 同步核心 + 全尺寸凸优化 + 媒体导出环境
uv sync --locked --extra fullscale --extra media

# 2. 运行 6-DOF 凸优化 + MuJoCo 4.0 无渲染接触仿真（结果持久化到 outputs/fullscale/sixdof/）
uv run towercatch fullscale-6dof

# 3. 从已保存结果导出 IEEE 跨双栏与中文学位论文矢量 PDF / 600 DPI PNG（无需重复求解）
uv run towercatch fullscale-plot --preset both

# 4. 从已保存轨迹离线渲染四阶段三维分镜图与多机位 GIF（Windows 原生走 GLFW，无需硬设 MUJOCO_GL=egl）
uv run towercatch record-fullscale --require-render

# 5. （可选）将程序化 PBR 贴图、STL 精模与场景 XML 重新生成到显式目录
uv run towercatch build-fullscale-assets --out outputs/fullscale/generated_assets

# 6. 运行全尺寸 6-DOF 自动化测试
uv run --locked --extra fullscale --extra media pytest -v tests/fullscale
```

> **Linux 无头环境提示**：在无显示器的 Linux 环境中执行 `record-fullscale` 或带 `--render` 运行时，可按驱动情况在命令前指定 `MUJOCO_GL=egl`；Windows 原生环境直接使用默认后端（GLFW），请勿硬编码 `MUJOCO_GL=egl`。

### 本地输出清单（均输出至被 `.gitignore` 忽略的 `outputs/fullscale/sixdof/`）
- `scvx_solution.npz`、`scvx_meta.json`、`catch_trajectory.npz`、`mujoco_6dof_summary.json`：无 pickle 的完整求解与 50 Hz 轨迹持久化文件，支持随时重画图表或离线重新渲染。
- `fig1_ieee_6dof_overview.{pdf,png}`：**IEEE ICRA/T-RO 跨双栏（`7.16 in`）**三联图（SCvx 残差与燃耗收敛曲线、三轴欧拉角与 $\pm 15^\circ$ TVC 摆角、3D 轨迹 + 6-DoF RGB 局部姿态坐标架与投影）。
- `fig2_cn_thesis_catch_phases.{pdf,png}`：**国内工学学位论文通栏（`5.80 in`）**三联时序图（宋体 + Times + STIX 公式混排，`add_task_phases` 三阶段色块划分：凸优化进场 → 双臂合拢 → 触轨关机与阻尼承重）。
- `mujoco_6dof_catch_storyboard.png` & `mujoco_6dof_catch_animation.gif`：MuJoCo 4.0 离屏渲染的四阶段三维分镜图与多机位动态回放。

---

## 4. 路线一：MuJoCo 4.0 原生高保真视觉升级（[`src/towercatch/fullscale/visual_assets.py`](../../src/towercatch/fullscale/visual_assets.py)）

为严格保证物理接触求解零退化（**视觉与碰撞严格解耦**），`visual_assets.py` 采用 `contype="0" conaffinity="0"` 视觉几何层 + `group="3"` 隐形碰撞核架构（预生成资产位于 `simulation/mjcf/fullscale/` 并随 wheel 一并打包）：
1. **程序化 PBR 风格高分贴图（`simulation/mjcf/fullscale/textures/`）**：
   - `booster_steel.png`（`1024×2048`）：304L 冷轧不锈钢 37 节 1.8 m 环焊缝、交错纵缝、180 道纵向加强筋微起伏、液氧/液甲烷低温霜带及再入/反推尾部烟熏热痕。
   - `interstage_vent.png`：双排 72 孔热分离排气环（Hot-staging Ring）深色金属贴图。
   - `starbase_pad.png` & `gulf_water.png`：Boca Chica 风化混凝土停机坪、OLM 导流灼烧斑、4 号公路标识、海滩沙地过渡及墨西哥湾波浪高光反射水面。
   - `steel_truss.png` & `rail_pad.png`：枪灰色工业桁架钢材与带警示斜纹的高可视度安全橙缓冲滑轨垫。
2. **程序化水密三维航天 STL 网格（`simulation/mjcf/fullscale/meshes/`）**：
   - `raptor_bell.stl`：拉瓦尔（de Laval）抛物面再生冷却猛禽 3 发动机喷管，箭尾完整排布 **33 台（外圈 20 + 中圈 10 + 中心 3 台）**，其中中心 3 台随实时三维 TVC 推力矢量四元数动态摆动（$\pm 15^\circ$）。
   - `gridfin_waffle.stl`：真正三维镂空 `±45°` 菱形钛合金华夫格栅格翼（Waffle Grid Fin），可在阳光下投射真实格栅阴影。
3. **9 节 146 m 开放式钢桁架塔 + 镂空筷子臂 + 甲烷氧马赫环尾焰**：
   - 塔架四角立柱、X 型交叉斜撑、顶部天车滑轮组、牵引钢缆、防雷针航空障碍灯、6 腿 OLM 发射台与远景 Starbase 低温储罐群。
   - 蓝白核心 + 3 枚离散超音速**马赫激波环（Mach Shock Diamonds）** + 金橙外焰晕 + 动态尾焰点光源 `plume_light`（随节流阀实时照亮塔架与机械臂底部，触轨关机后平滑熄灭）。

---

## 5. 开源航天社区 Starship / Super Heavy / Mechazilla 3D 精模资源与导入规范

若需进一步替换为外部高精度社区网格，以下是经核实的开源/免费社区 3D 资源清单及许可证说明（具体许可核验登记见 [third_party_assets.md](../../references/spacex-mechazilla/third_party_assets.md)；本清单仅作外部资料参考，不自动构成再分发授权）：

| 资源名称与链接 | 包含资产 | 格式 | 许可协议 | 适配 MuJoCo 工程建议 |
| :--- | :--- | :--- | :--- | :--- |
| [**SAMCG14 / StarshipLaunchExpansion**](https://github.com/SAMCG14/StarshipLaunchExpansion) | Starbase OLIT 发射塔、铰接筷子臂、BQD/SQD 摆臂、OLM、储罐区 | `.mu` / `.dds`（Blender `io_object_mu` 插件直转 `.obj`/`.stl`） | **MIT 开源许可** | 许可证最友好（可自由修改分发），部件已按运动副拆分 |
| [**Anubiz3D — Orbital Launch Tower Mechazilla (#151408)**](https://www.printables.com/model/151408-spacex-starship-orbital-lauch-tower-mechazilla-wit) | 模块化塔节、独立左右筷子臂（`left/right_chopstick.stl`）、滑车、OLM、GSE 储罐及 **173 MB Fusion 360 参数化 CAD 源档（`.f3z`）** | `.stl` / `.f3z` / `.skp` / `.3mf` | Printables 免费下载（CC 非商业系列） | 含独立左右机械臂与滑车 STL，最易直接绑定至 `arm_left` / `arm_right` |
| [**Clarence365 — SpaceX Starship Block 3**](https://sketchfab.com/3d-models/spacex-starship-block-3-6f6c6f88a3eb4b4d822fdca66733fbb2) & [**S24 + B7 V4**](https://sketchfab.com/3d-models/spacex-starship-ship-24-booster-7-v4-97875d14b63e4b9ca9ed425ef4253306) | 最新 Block 3 星舰与超重助推器、Raptor 3 喷管群、一体式热分离环、栅格翼 | `.glb` / `.gltf` / `.usdz`（转 `.obj` + `.png`） | **CC Attribution (CC-BY 4.0)** | 原始面数约 `880k` 三角面，导入前需在 Blender 执行 `Decimate` 减面至 `< 50k` |
| [**Josefson — 1:144 Starship & OLIT (#745422)**](https://www.printables.com/model/745422-spacex-starship-and-orbital-launch-tower-1144-scal) & [**Block 2 Booster (#1215879)**](https://www.printables.com/model/1215879-spacex-starship-super-heavy-booster-block-2-1144-s) | 1:144 全尺寸比例助推器、星舰与 Mechazilla 发射塔分件 | `.stl` | Printables 免费下载 | 毫米单位 `1:144` 模型在 MuJoCo 中设置 `scale="0.144 0.144 0.144"` 即还原 1:1 米制真尺寸 |
| [**Kari1407 / Starship-Expansion-Project**](https://github.com/Kari1407/Starship-Expansion-Project) | 社区公认精度极高的星舰/超重各级箭体、33 台猛禽舱段、热分离环与挂耳 | `.mu` / `.dds` | 代码 GPL；**美术资产 All Rights Reserved** | 仅供个人本地学习研究，不可用于开源再分发或商业用途 |

### 外部精模无损接入 `mechazilla_scene.xml` 三步法
1. **减面与坐标对齐**：在 Blender 中将网格减面至 `< 50,000` 三角面（MuJoCo 单个 `<mesh>` 上限约 `200k` 面，精简后软件离屏渲染快 `10×`），导出 `.obj` 或二进制 `.stl` 放入工作目录的 `meshes/`。
2. **注册 `<asset>` 网格与缩放**：
   ```xml
   <mesh name="ext_superheavy_visual" file="superheavy_b3_decimated.obj" scale="1.0 1.0 1.0"/>
   ```
   （若原 STL 为毫米单位 `1:144` 比例模型，则 $1\text{ mm} \times 144 = 0.144\text{ m}$，直接填 `scale="0.144 0.144 0.144"`）。
3. **视觉-物理分离挂载**：将现有碰撞几何体加上 `group="3"` 隐藏显示，保留其 `contype="1" conaffinity="1"` 精确原语碰撞，同时在同一刚体下挂载纯视觉网格：
   ```xml
   <geom name="booster_visual_mesh" type="mesh" mesh="ext_superheavy_visual"
         pos="0 0 -26.0" contype="0" conaffinity="0"/>
   ```
   这样既获得电影级外观细节，又可保证凸优化闭环与接触力求解 `100%` 稳定不穿透。
