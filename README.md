# TowerCatch

TowerCatch 是一套塔式助推器回收台架的简化模型。目前主要调整 CAD 装配，检查抱臂张开时的间隙，以及助推器落座时承力接头和顶轨的配合。

## 查看当前设计

两根抱臂装在包塔滑架上。助推器两侧各有一个径向支架与向下的 Ø28 平底圆柱支脚组成的承力接头，落座时由臂顶的轨面承托。臂内侧的弧形缓冲盒与箭体侧壁相切。当前模型的塔高为 3650 mm，轨面高为 2737.5 mm。

<img src="cad/exports/catch_detail.png" width="540" alt="接头局部的落座装配，两侧承力接头搭在轨面上，缓冲盒与壳体相切。">

| 想看什么 | 从哪里开始 |
| --- | --- |
| 塔架、滑架和双臂的位置 | [总览图](cad/exports/overview.png) · [俯视图](cad/exports/plan.png) |
| 空间桁架抱臂根部与滑架上下同轴承重关系 | [臂根空间桁架与承重座近景](cad/exports/root_detail.png) · [包塔滑架近景](cad/exports/carriage_detail.png) |
| 落座时支脚和轨怎么接触 | [接头局部图](cad/exports/catch_detail.png) · [偏移俯视图](cad/exports/offset_plan.png) · [落座总装 STEP](cad/exports/TowerCatch_parallel.step) · [三维预览 GLB](cad/exports/TowerCatch_parallel.glb) |
| 开臂后给助推器留出多少空间 | [张开总装 STEP](cad/exports/TowerCatch_open.step) · [三维预览 GLB](cad/exports/TowerCatch_open.glb) |
| 名义尺寸、坐标和零件原点 | [CAD 装配说明](docs/04_text2cad_workflow.md) |

## 修改模型

从 [几何参数](cad/catch_geometry.py) 修改塔高、轨面位置或箭体尺寸。各零件的形状在 `cad/` 下定义，[装配脚本](cad/assembly.py) 负责放置零件并检查接头与轨面搭接、滑架行程和干涉。修改尺寸后，重新生成总装和预览图，再对照张开与落座两种姿态检查。

在项目根目录运行以下 Windows PowerShell 命令。首次使用需要 Python 3.12 和 uv。

```powershell
uv venv --python 3.12 cad/.venv
uv pip install --python cad/.venv/Scripts/python.exe -r cad/requirements.txt
cad/.venv/Scripts/python.exe cad/assembly.py
cad/.venv/Scripts/python.exe cad/render_views.py
```

Git 保存参数化源码、两种姿态的总装和预览图，便于直接打开评审。单个零件的 STEP 和 STL 会随总装生成在 `cad/exports/parts/`。

## 运行早期夹持仿真

仓库另附一套 MuJoCo 模型，用于研究抱臂与圆柱壳体之间的侧向夹持力。默认工况由吊绳承担全部重量。当前 CAD 的双接头落座承载仍待动力学验证。

```powershell
uv sync --locked
uv run towercatch preflight
uv run towercatch run
uv run pytest -q
```

单次运行在 `outputs/` 下生成时序数据 `timeseries.csv`、参数、摘要和曲线。运行结果保留在本机。其他设计说明和资料见[文档索引](docs/README.md)与[参考来源](references/SOURCES.md)。
