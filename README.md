# TowerCatch

TowerCatch 是一套面向塔式火箭回收的完整研究与仿真仓库，按**“全尺寸原型机理与 6-DOF 凸优化仿真 → 缩比瓶颈与无人机携箭功能同构映射 → 桌面级缩比验证机（无人机 + 一级助推器 + 塔架抱臂）”**递进展开：

```mermaid
flowchart LR
    S1["阶段一：全尺寸 6-DOF 调研与凸优化 (fullscale)"] --> BR["缩比瓶颈与四旋翼携箭同构映射"]
    BR --> S2["阶段二：桌面级缩比验证机 (CAD / 飞控 / 落轨)"]
    L0["侧向导纳与触觉受控滑移基线 (legacy / 触觉小平台)"] -. "重载反证支脚承重 + 轻载/预触轨受控滑移耗能" .-> S2
```

| 研究阶段 | 核心内容 | 入口与快速开始 |
| :--- | :--- | :--- |
| **总体演进与逻辑总纲** | 四层递进框架、Froude 缩比瓶颈、四旋翼携箭同构映射与**触觉受控滑移主动摩擦缓冲/两段式复合捕获** | [01 系统演进与等效映射](docs/01_system_concept.md) |
| **阶段一：全尺寸原型调研与 6-DOF 仿真（`fullscale`）** | SpaceX OLIT/Mechazilla 实现原理、参数与 1:50 Froude 映射、Flight 4–15 复盘、**LCvx + 14 维 6-DOF SCvx 回收轨迹凸优化**及 MuJoCo 4.0 双挂耳缓冲接触 | [全尺寸主线说明](docs/fullscale/README.md) · [6-DOF 凸优化与接触指南](docs/fullscale/04_6dof_convex_mujoco_guide.md) · [模型口径边界](docs/fullscale/model_boundaries.md) |
| **阶段二：桌面级缩比验证机（`cad` + `flight` + `rail`）** | 参数化 CAD 总装（塔高 3650 mm、轨面 2737.5 mm）、四旋翼 $\mathrm{SE}(3)$ 携一级火箭进近与塔架双抱臂支脚落轨接载 | [阶段二桌面级验证机](#阶段二桌面级缩比验证机参数化-cad-与落轨接载) · [CAD 装配说明](docs/02_cad_assembly.md) · [落轨与四旋翼动力学](docs/03_rail_and_drone_dynamics.md) |
| **缩比理论、路线图与侧向滑移基线** | 跨尺度相似律与受控滑移耗能包络；验证风险与小平台/塔架侧向导纳滑移基线 | [05 相似律与受控滑移推导](docs/05_theory_and_scaling.md) · [04 验证路线图](docs/04_validation_roadmap.md) · [06 实体台架参考](docs/06_hardware_bench_spec.md) · [侧向导纳/滑移基线](docs/legacy_shell_clamp/README.md) |

## 阶段一：全尺寸 6-DOF 凸优化与 MuJoCo 4.0 接触仿真

全尺寸模块位于 `src/towercatch/fullscale/`（场景资产位于 `simulation/mjcf/fullscale/`），围绕 72.3 m Super Heavy Block 3 与 146 m OLIT 建立阶段二验证机的物理上游与基准约束：
- **承载机理与避撞约束**：通过结构原理拆解确立“加强环挂耳受拉托举、滑轨缓冲吸能”，而非易引发薄壁屈曲的筒身侧向硬夹；
- **6-DOF 凸优化轨迹制导**：在三维沿海横风下联合求解 LCvx 热启动与 14 维 6-DOF SCvx（显式包含避塔禁飞面、箭体倾角锥与 $\pm 15^\circ$ TVC 摆角约束，开环位置误差达毫米级）；
- **双挂耳接触关机与缓冲**：以双挂耳 `180 kN` 实测法向力触发猛禽平滑关机，并通过 `0.95 m` 阻尼滑动副将冲击过载压低至约 `1.14g`。

所有本地运行产物输出至被 `.gitignore` 忽略的 `outputs/fullscale/`：

```powershell
uv sync --locked --extra fullscale --extra media
uv run towercatch fullscale-6dof
uv run towercatch fullscale-plot --preset both
uv run towercatch record-fullscale --require-render
```

## 从全尺寸到桌面级验证机：等效映射与四步解耦路线

在实验室尺度下，按 Froude 相似律直接缩比（$\lambda = 1/36 \sim 1/50$）会把时间尺度压缩 $6 \sim 7$ 倍，导致控制延迟容忍度急剧收窄，且室内无法安全开展火箭热试车。为此，阶段二采用**`4.0 kg` 四旋翼顶载 `12.0 kg / 2.0 m` 一级助推器（组合体 `16.0 kg`）**作为可控代飞载体——既完整保留了细长偏心大惯量跨度（俯仰/横滚惯量较裸机跃升 **`19.6×`**、$J_{xx}/J_{zz} \approx 9.4$）、欠驱动平动-倾角耦合以及“进近 → 悬停 → 闭臂 → 缓降 → 双轨接触确认 → 推力卸载”全时序门控，又可在室内安全重复调试（详见[01 系统演进与等效映射](docs/01_system_concept.md)）：

1. **Step 0（侧向接触与受控滑移基线）**：`towercatch preflight / run` 一方面定量证明 `12 kg` 纯摩擦承重在 `120 N·m` 电机下静态安全系数仅 `1.51`、重载长期承重必须转向支脚落轨，另一方面为合适质量（`~0.5–1.5 kg`）**小型触觉指尖受控滑移平台**与后续塔架**预触轨受控滑移缓冲**提供 `fn`/`ft`/`slip_max_m`/`friction_utilization_max` 仿真与指标管线；
2. **Step 1（结构与载荷旁路）**：`cad/` 建立 `3.65 m` 塔架、高耸三弦桁架臂与同轴框架轴承（旁路回转电机弯矩），静态校核张开间隙与 ±80 mm 落轨搭接；
3. **Step 2（纯接触与滤波标定）**：`towercatch cad-sim` 用吊绳剥离飞控姿态扰动，独立校验双支脚落轨、导坡引导与因果 `OneEuroFilter` 卸载门限；
4. **Step 3（飞控消融 → 携箭落轨闭环）**：`towercatch drone-bench` 先在无塔架空间对比 `4 kg` 裸机与 `16 kg` 携箭飞控抗扰性能，再由 `towercatch drone-sim` 完成完整携箭入塔接载闭环。

## 阶段二：桌面级缩比验证机（参数化 CAD 与落轨接载）

### 查看当前设计

桌面级缩比验证机采用参数化 CAD 总装，两根抱臂装在包塔滑架上。助推器两侧各有一个径向支架与向下的 Ø28 平底圆柱支脚组成的承力接头，落座时由臂顶的轨面承托。臂内侧的弧形缓冲盒与箭体侧壁相切。当前模型的塔高为 3650 mm，轨面高为 2737.5 mm。

<img src="cad/exports/catch_detail.png" width="540" alt="接头局部的落座装配，两侧承力接头搭在轨面上，缓冲盒与壳体相切。">

| 想看什么 | 从哪里开始 |
| --- | --- |
| 塔架、滑架和双臂的位置 | [总览图](cad/exports/overview.png) · [俯视图](cad/exports/plan.png) |
| 空间桁架抱臂根部与滑架上下同轴承重关系 | [臂根空间桁架与承重座近景](cad/exports/root_detail.png) · [包塔滑架近景](cad/exports/carriage_detail.png) |
| 落座时支脚和轨怎么接触 | [接头局部图](cad/exports/catch_detail.png) · [偏移俯视图](cad/exports/offset_plan.png) · [生成落座总装（STEP / GLB）](#本地生成总装) |
| 开臂后给助推器留出多少空间 | [生成张开总装（STEP / GLB）](#本地生成总装) |
| 名义尺寸、坐标和零件原点 | [CAD 装配说明](docs/02_cad_assembly.md) |

### 修改模型

从 [几何参数](cad/catch_geometry.py) 修改塔高、轨面位置或箭体尺寸。各零件的形状在 `cad/` 下定义，[装配脚本](cad/assembly.py) 负责放置零件并检查接头与轨面搭接、滑架行程和干涉。修改尺寸后，重新生成总装和预览图，再对照张开与落座两种姿态检查。

### 本地生成总装

首次使用需要 Python 3.12 和 uv。在项目根目录用 Windows PowerShell 创建 CAD 环境并安装依赖。

```powershell
uv venv --python 3.12 cad/.venv
uv pip install --python cad/.venv/Scripts/python.exe -r cad/requirements.txt
```

运行装配脚本，一次生成落座与张开两种姿态。

```powershell
cad/.venv/Scripts/python.exe cad/assembly.py
```

在本地 `cad/exports/` 中，落座总装为 `TowerCatch_parallel.step` 和 `TowerCatch_parallel.glb`，张开总装为 `TowerCatch_open.step` 和 `TowerCatch_open.glb`。独立零件随总装生成在 `cad/exports/parts/`。

仓库保留 10 张 PNG 预览图，可直接查看。修改模型后，运行 `cad/.venv/Scripts/python.exe cad/render_views.py` 更新预览图。

## 组会演示：无人机携一级火箭下降接载

[播放无人机固连一级火箭的 MuJoCo 演示（MP4）](assets/demo/drone_catch.mp4)。四旋翼通过刚性支架连接在一级火箭顶部，从塔外高空斜向进场，在双轨正上方悬停对中。抱臂在箭体下方闭合，组合体再沿竖直方向缓降，使两侧支脚落在轨面上。双侧建立支承后，四旋翼逐步减小推力，顶轨接过无人机与火箭的总重量。

在项目根目录运行以下命令可重算轨迹并录制视频。两段演示的每个 MuJoCo 机位都以 1920 × 1080 渲染，再裁切排入双视图画面；成片为 1920 × 1080、恒定 30 帧/秒。录制使用上面的 CAD 总装 GLB，需要 FFmpeg 和中文字库。无人机采用演示用的质量、惯量、旋翼布局和推力限值。

```powershell
uv run towercatch drone-sim
uv run towercatch record-drone
```

跨尺度 B1/B2 已接入同一捕获闭环：`--planner convex` 启用 SOCP 进近，`--rail-compliance` 启用弹簧-阻尼轨，
`--compensator dob`（亦可选 `adaptive`）接入抗扰补偿，`--disturbed` 注入扰动，`--motor-tau 0.02` 设置一阶旋翼推力延迟。
凸优化依赖可先用 `uv sync --locked --extra fullscale` 安装，再运行：

以下桌面级命令以完整仓库 checkout 为运行环境。[`pyproject.toml`](pyproject.toml) 的 wheel 仅打包
`src/towercatch` 与全尺寸 MJCF 资源，未包含 `configs/`、桌面级 `simulation/mjcf/`、`cad/` 或 CAD 导出件；
单独安装 wheel 不会提供这些默认配置与演示资源。

```powershell
uv run towercatch drone-sim --planner convex --max-tilt-deg 12.0 --keepout-x 1.18
uv run towercatch drone-sim --planner convex --rail-compliance --compensator dob --disturbed --motor-tau 0.02
```

运行 `uv run towercatch drone-plot`（或 `uv run python scripts/plot_drone_catch.py`）可生成遵从 `maniplot` 规范的 `outputs/drone_demo/flight_and_forces.png/.pdf`，展示位置/水平距跟踪、四路旋翼推力分配及向双轨转移载荷的过程。亦可通过原脚本入口 `uv run python scripts/simulate_drone_catch.py` 与 `uv run python scripts/record_drone_demo.py` 直接调用。若需剥离塔架碰撞、单独评测飞控的连续三维 8 字消融与抗风/质量失配自适应/扰动观测控制性能，可运行 `uv run towercatch drone-bench`（默认 `--payload both` 同时对比「不带一级箭体 4.0 kg 裸四旋翼」与「带一级箭体 16.0 kg 携箭组合体」，亦可选 `bare-drone` 或 `with-booster`），在 `outputs/drone_benchmarks/` 生成双构型汇总报告 `summary.md`、各自对比图与跨构型四联图 `payload_comparison.png/.pdf`；再运行 `uv run towercatch record-flight`（或在 `drone-bench` 后加 `--render-scenes`）可生成 `payload_scene_comparison.png` 等 MuJoCo 3D 空间场景图及双构型同屏对比视频 `drone_bench.mp4`。底层 `MjSpec` 场地、塔架、箭体与四旋翼可插拔子模块定义于 `src/towercatch/modules.py`。`outputs/drone_demo/trajectory.csv` 保存逐步参考位置、实际位姿、推力和接触力，`summary.json` 汇总跟踪和接载结果。视频中的左右轨支承力均按世界坐标向上为正，轨道局部力的正方向见[左右轨坐标系](docs/03_rail_and_drone_dynamics.md#左右轨的力坐标系)。

## 组会演示：用 CAD 总装模拟支脚落轨

[播放 MuJoCo 抱臂接载动画（MP4）](assets/demo/towercatch.mp4)。该工况用吊绳替代飞行器以单独剥离并标定纯支脚落轨接触与滤波卸载门限。画面取自 `cad/exports/TowerCatch_parallel.glb` 的塔架、滑架、左右桁架臂和助推器。12 kg 箭体以 0.2 m/s 的初速度下降，抱臂跟踪平滑闭合角指令，两侧 Ø28 支脚落在距地 2.7375 m 的顶轨上。双侧持续落座后，吊绳逐步卸载。近景与整机画面共用同一条 MuJoCo 轨迹。

在项目根目录运行以下命令可重新录制，需要系统能调用 FFmpeg，并有中文字库可供视频标注。如缺少本地 GLB，先按上面的步骤生成总装。

```powershell
uv run towercatch cad-sim
uv run towercatch record-cad
```

已实现 B2 柔性阻尼轨与 B3 两段式侧缓冲预制动，可分别复现非对称落座和触轨前减速工况；预制动触轨后永久释放：

```powershell
uv run towercatch cad-sim --rail-compliance --descent-speed 0.45 --roll-offset-deg 2.0
uv run towercatch cad-sim --prebrake --descent-speed 0.38
```

运行 `uv run towercatch cad-plot`（或 `uv run python scripts/plot_cad_forces.py`）可以从同一轨迹生成 `outputs/cad_demo/contact_forces.png`，对照卸载全过程和落座瞬间的原始、滤波反力；原脚本入口 `scripts/simulate_cad_catch.py` 与 `scripts/record_demo.py` 同样保持兼容。

演示对应的逐步数据和结果保存在 `outputs/cad_demo/trajectory.csv` 和 `summary.json`。原始轨面竖向反力为 `support_l_N` 和 `support_r_N`，对应的 One Euro 输出为 `filtered_support_l_N` 和 `filtered_support_r_N`，吊载张力为 `hoist_T`，单位均为牛顿。CAD 外形参与渲染，动力学采用按 CAD 尺寸生成的支脚、轨面、导坡及侧垫碰撞几何。质量、惯量和接触参数属于演示假设。

## 侧向导纳/受控滑移基线与全仓验证

项目另附一套侧向壳体接触与主动导纳仿真模型（`src/towercatch/` 根模块），具备双重研究角色：在 `12 kg` 重载下定量揭示纯摩擦长期承重的安全裕度边界（静态 `SF=1.51`），同时为合适质量范围的**小型触觉指尖受控滑移制动实验**及塔架**触轨前滑移预制动**提供切向/法向力比与滑移量统计流水线。默认工况由吊绳承担全部重量，原始力和 One Euro 滤波反馈可在时序数据中对照，控制方程与信号流见[夹持控制说明](docs/legacy_shell_clamp/workflow_and_control.md)。

```powershell
uv sync --locked
uv run python scripts/verify_all.py
uv run python scripts/verify_all.py --profile full --render required --strict
uv run towercatch preflight
uv run towercatch run
uv run towercatch preflight --config configs/tactile_controlled_slip.yaml
uv run towercatch run --config configs/tactile_controlled_slip.yaml
```

新增 B3 配置 [`tactile_controlled_slip.yaml`](configs/tactile_controlled_slip.yaml) 使用 `ControlledSlipController`，
已在 `1.0 kg` 轻载模型实现反馈制动与锁止，记录 `slip_energy_dissipated_J`、`arrest_time_after_contact_s`；
耗能指标按一维轴向下降功积分，侧向或扭转滑移时为近似量；滑移预算耗尽且仍在下降时继续紧急制动。
`toy` 管线与 `mujoco` 仿真均有回归测试，实机标定待办见 [04 验证路线图](docs/04_validation_roadmap.md)。

`verify_all.py` 默认（`--profile core`）执行全仓 Ruff 检查、Preflight 自检、核心 Pytest 回归测试与闭环冒烟；加 `--profile full --render required --strict` 将同步校验全尺寸 6-DOF 凸优化与接触测试、绘图回退、渲染与文档完整性。单次 `towercatch run` 在 `outputs/` 下生成时序数据 `timeseries.csv`、参数、摘要和曲线，运行结果保留在本机。其他设计说明和资料见[文档索引](docs/README.md)与[参考来源](references/SOURCES.md)。
