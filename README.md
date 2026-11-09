# TowerCatch

TowerCatch 是一套塔式助推器回收台架的简化模型。目前主要调整 CAD 装配，检查抱臂张开时的间隙，以及助推器落座时承力接头和顶轨的配合。

## 查看当前设计

两根抱臂装在包塔滑架上。助推器两侧各有一个径向支架与向下的 Ø28 平底圆柱支脚组成的承力接头，落座时由臂顶的轨面承托。臂内侧的弧形缓冲盒与箭体侧壁相切。当前模型的塔高为 3650 mm，轨面高为 2737.5 mm。

<img src="cad/exports/catch_detail.png" width="540" alt="接头局部的落座装配，两侧承力接头搭在轨面上，缓冲盒与壳体相切。">

| 想看什么 | 从哪里开始 |
| --- | --- |
| 塔架、滑架和双臂的位置 | [总览图](cad/exports/overview.png) · [俯视图](cad/exports/plan.png) |
| 空间桁架抱臂根部与滑架上下同轴承重关系 | [臂根空间桁架与承重座近景](cad/exports/root_detail.png) · [包塔滑架近景](cad/exports/carriage_detail.png) |
| 落座时支脚和轨怎么接触 | [接头局部图](cad/exports/catch_detail.png) · [偏移俯视图](cad/exports/offset_plan.png) · [生成落座总装（STEP / GLB）](#本地生成总装) |
| 开臂后给助推器留出多少空间 | [生成张开总装（STEP / GLB）](#本地生成总装) |
| 名义尺寸、坐标和零件原点 | [CAD 装配说明](docs/04_text2cad_workflow.md) |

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

## 组会演示：用 CAD 总装模拟支脚落轨

[播放 MuJoCo 抱臂接载动画（MP4）](assets/demo/towercatch.mp4)。画面取自 `cad/exports/TowerCatch_parallel.glb` 的塔架、滑架、左右桁架臂和助推器。12 kg 箭体以 0.2 m/s 的初速度下降，抱臂跟踪平滑闭合角指令，两侧 Ø28 支脚落在距地 2.7375 m 的顶轨上。双侧持续落座后，吊绳逐步卸载。近景与整机画面共用同一条 MuJoCo 轨迹。

在项目根目录运行以下命令可重新录制，需要系统能调用 FFmpeg，并有中文字库可供视频标注。如缺少本地 GLB，先按上面的步骤生成总装。

```powershell
uv run python scripts/simulate_cad_catch.py
uv run python scripts/record_demo.py
```

运行 `uv run python scripts/plot_cad_forces.py` 可以从同一轨迹生成 `outputs/cad_demo/contact_forces.png`，对照卸载全过程和落座瞬间的原始、滤波反力。

演示对应的逐步数据和结果保存在 `outputs/cad_demo/trajectory.csv` 和 `summary.json`。原始轨面竖向反力为 `support_l_N` 和 `support_r_N`，对应的 One Euro 输出为 `filtered_support_l_N` 和 `filtered_support_r_N`，吊载张力为 `hoist_T`，单位均为牛顿。CAD 外形参与渲染，动力学采用按 CAD 尺寸生成的支脚、轨面、导坡及侧垫碰撞几何。质量、惯量和接触参数属于演示假设。

## 运行早期夹持仿真

仓库另附一套独立的侧向夹持模型，通过主动导纳调节法向力，默认工况由吊绳承担全部重量。原始力和 One Euro 滤波反馈可在时序数据中对照。控制方程与信号流见[夹持控制说明](docs/03_workflow_and_control.md)。

```powershell
uv sync --locked
uv run towercatch preflight
uv run towercatch run
uv run pytest -q
```

单次运行在 `outputs/` 下生成时序数据 `timeseries.csv`、参数、摘要和曲线。运行结果保留在本机。其他设计说明和资料见[文档索引](docs/README.md)与[参考来源](references/SOURCES.md)。
