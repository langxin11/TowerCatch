# TowerCatch

TowerCatch 是一套面向塔式火箭回收的完整研究与仿真仓库，按**“全尺寸原型机理与 6-DOF 凸优化仿真 → 桌面级缩比验证机（无人机 + 一级助推器 + 塔架抱臂）”**两阶段主线组织：

| 研究阶段 | 核心内容 | 入口与快速开始 |
| :--- | :--- | :--- |
| **阶段一：全尺寸原型调研与 6-DOF 仿真（`fullscale`）** | SpaceX OLIT/Mechazilla 实现原理、参数与 1:50 Froude 映射、Flight 4–15 复盘、**LCvx + 14 维 6-DOF SCvx 回收轨迹凸优化**及 MuJoCo 4.0 双挂耳缓冲接触 | [全尺寸主线说明](docs/fullscale/README.md) · [6-DOF 凸优化与接触指南](docs/fullscale/04_6dof_convex_mujoco_guide.md) · [模型口径边界](docs/fullscale/model_boundaries.md) |
| **阶段二：桌面级缩比验证机（`cad` + `flight` + `rail`）** | 参数化 CAD 总装（塔高 3650 mm、轨面 2737.5 mm）、四旋翼 $\mathrm{SE}(3)$ 携一级火箭进近与塔架双抱臂支脚落轨接载 | [下方设计总览与组会演示](#查看当前设计) · [CAD 装配说明](docs/02_cad_assembly.md) · [落轨与四旋翼动力学](docs/03_rail_and_drone_dynamics.md) |
| **缩比理论与硬件参考** | 多体接触力学推导、Froude 缩比边界与实体台架候选规格 | [05 理论与缩比](docs/05_theory_and_scaling.md) · [06 实体台架参考](docs/06_hardware_bench_spec.md) |
| **历史基线归档（`legacy_shell_clamp`）** | 早期侧向壳体摩擦夹持与主动导纳控制对照模型 | [早期夹持归档](docs/legacy_shell_clamp/README.md) |

## 阶段一：全尺寸 6-DOF 凸优化与 MuJoCo 4.0 接触仿真

全尺寸模块位于 `src/towercatch/fullscale/`（场景资产位于 `simulation/mjcf/fullscale/`），实现 72.3 m Super Heavy Block 3 在三维沿海横风下的两阶段凸优化回收制导（LCvx 热启动 + 14 维 6-DOF SCvx）与 146 m OLIT 双挂耳缓冲滑轨接触仿真。所有本地运行产物输出至被 `.gitignore` 忽略的 `outputs/fullscale/`：

```powershell
uv sync --locked --extra fullscale --extra media
uv run towercatch fullscale-6dof
uv run towercatch fullscale-plot --preset both
uv run towercatch record-fullscale --require-render
```

## 查看当前设计

桌面级缩比验证机采用参数化 CAD 总装，两根抱臂装在包塔滑架上。助推器两侧各有一个径向支架与向下的 Ø28 平底圆柱支脚组成的承力接头，落座时由臂顶的轨面承托。臂内侧的弧形缓冲盒与箭体侧壁相切。当前模型的塔高为 3650 mm，轨面高为 2737.5 mm。

<img src="cad/exports/catch_detail.png" width="540" alt="接头局部的落座装配，两侧承力接头搭在轨面上，缓冲盒与壳体相切。">

| 想看什么 | 从哪里开始 |
| --- | --- |
| 塔架、滑架和双臂的位置 | [总览图](cad/exports/overview.png) · [俯视图](cad/exports/plan.png) |
| 空间桁架抱臂根部与滑架上下同轴承重关系 | [臂根空间桁架与承重座近景](cad/exports/root_detail.png) · [包塔滑架近景](cad/exports/carriage_detail.png) |
| 落座时支脚和轨怎么接触 | [接头局部图](cad/exports/catch_detail.png) · [偏移俯视图](cad/exports/offset_plan.png) · [生成落座总装（STEP / GLB）](#本地生成总装) |
| 开臂后给助推器留出多少空间 | [生成张开总装（STEP / GLB）](#本地生成总装) |
| 名义尺寸、坐标和零件原点 | [CAD 装配说明](docs/02_cad_assembly.md) |

## 修改模型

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

运行 `uv run towercatch drone-plot`（或 `uv run python scripts/plot_drone_catch.py`）可生成遵从 `maniplot` 规范的 `outputs/drone_demo/flight_and_forces.png/.pdf`，展示位置/水平距跟踪、四路旋翼推力分配及向双轨转移载荷的过程。亦可通过原脚本入口 `uv run python scripts/simulate_drone_catch.py` 与 `uv run python scripts/record_drone_demo.py` 直接调用。若需剥离塔架碰撞、单独评测飞控的连续三维 8 字消融与抗风/质量失配自适应/扰动观测控制性能，可运行 `uv run towercatch drone-bench`（默认 `--payload both` 同时对比「不带一级箭体 4.0 kg 裸四旋翼」与「带一级箭体 16.0 kg 携箭组合体」，亦可选 `bare-drone` 或 `with-booster`），在 `outputs/drone_benchmarks/` 生成双构型汇总报告 `summary.md`、各自对比图与跨构型四联图 `payload_comparison.png/.pdf`；再运行 `uv run towercatch record-flight`（或在 `drone-bench` 后加 `--render-scenes`）可生成 `payload_scene_comparison.png` 等 MuJoCo 3D 空间场景图及双构型同屏对比视频 `drone_bench.mp4`。底层 `MjSpec` 场地、塔架、箭体与四旋翼可插拔子模块定义于 `src/towercatch/modules.py`。`outputs/drone_demo/trajectory.csv` 保存逐步参考位置、实际位姿、推力和接触力，`summary.json` 汇总跟踪和接载结果。视频中的左右轨支承力均按世界坐标向上为正，轨道局部力的正方向见[左右轨坐标系](docs/03_rail_and_drone_dynamics.md#左右轨的力坐标系)。

## 组会演示：用 CAD 总装模拟支脚落轨

[播放 MuJoCo 抱臂接载动画（MP4）](assets/demo/towercatch.mp4)。画面取自 `cad/exports/TowerCatch_parallel.glb` 的塔架、滑架、左右桁架臂和助推器。12 kg 箭体以 0.2 m/s 的初速度下降，抱臂跟踪平滑闭合角指令，两侧 Ø28 支脚落在距地 2.7375 m 的顶轨上。双侧持续落座后，吊绳逐步卸载。近景与整机画面共用同一条 MuJoCo 轨迹。

在项目根目录运行以下命令可重新录制，需要系统能调用 FFmpeg，并有中文字库可供视频标注。如缺少本地 GLB，先按上面的步骤生成总装。

```powershell
uv run towercatch cad-sim
uv run towercatch record-cad
```

运行 `uv run towercatch cad-plot`（或 `uv run python scripts/plot_cad_forces.py`）可以从同一轨迹生成 `outputs/cad_demo/contact_forces.png`，对照卸载全过程和落座瞬间的原始、滤波反力；原脚本入口 `scripts/simulate_cad_catch.py` 与 `scripts/record_demo.py` 同样保持兼容。

演示对应的逐步数据和结果保存在 `outputs/cad_demo/trajectory.csv` 和 `summary.json`。原始轨面竖向反力为 `support_l_N` 和 `support_r_N`，对应的 One Euro 输出为 `filtered_support_l_N` 和 `filtered_support_r_N`，吊载张力为 `hoist_T`，单位均为牛顿。CAD 外形参与渲染，动力学采用按 CAD 尺寸生成的支脚、轨面、导坡及侧垫碰撞几何。质量、惯量和接触参数属于演示假设。

## 全仓验证与早期夹持仿真

项目另附一套独立的早期壳体侧向夹持模型（`src/towercatch/` 根模块），通过主动导纳调节法向力，默认工况由吊绳承担全部重量。原始力和 One Euro 滤波反馈可在时序数据中对照。控制方程与信号流见[夹持控制说明](docs/legacy_shell_clamp/workflow_and_control.md)。

```powershell
uv sync --locked
uv run python scripts/verify_all.py
uv run python scripts/verify_all.py --profile full --render required --strict
uv run towercatch preflight
uv run towercatch run
```

`verify_all.py` 默认（`--profile core`）执行全仓 Ruff 检查、Preflight 自检、核心 Pytest 回归测试与闭环冒烟；加 `--profile full --render required --strict` 将同步校验全尺寸 6-DOF 凸优化与接触测试、绘图回退、渲染与文档完整性。单次 `towercatch run` 在 `outputs/` 下生成时序数据 `timeseries.csv`、参数、摘要和曲线，运行结果保留在本机。其他设计说明和资料见[文档索引](docs/README.md)与[参考来源](references/SOURCES.md)。
