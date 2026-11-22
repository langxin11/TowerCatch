# `spacex-mechazilla` 源项目溯源与整合说明

- **源位置**：Google Drive 文件夹 `spacex-mechazilla`（ID: `1h6SRKUzFChJCUMdkcXaDDIqQuA9bS4_s`）
- **合并日期**：2026-11-22
- **目标仓库与分支**：`langxin11/TowerCatch`，分支 `feat/unify-spacex-mechazilla`（基于 `main` @ `5ec8898`）
- **整合策略**：方案 B（深度融合成单一 `towercatch` Python 包，新增单层扁平子域 `src/towercatch/fullscale/`）

## 范围与裁剪记录

1. **完整迁入（代码与场景）**：
   - `sim_6dof/` 6-DOF 两阶段凸优化（LCvx 热启动 + 14 维 SCvx）、MuJoCo 4.0 三维双挂耳接触仿真、程序化 PBR/STL 资产生成器及绘图/渲染管线；
   - `simulation/mjcf/fullscale/` 下的 `mechazilla_scene.xml`、2 个 STL 网格与 6 张贴图（同步通过 Hatch `force-include` 纳入 wheel 与 sdist）。
2. **完整无损保留（关键文档）**：
   - 源 `README.md` 与 `docs/01~04` 的全部原理拆解、参数表、1:50 Froude 映射、Flight 4–15 复盘、七大难题、LCvx/SCvx 数学指南与开源社区 3D 资产许可表全部迁入 `docs/fullscale/`；
   - 仅将其中指向已剔除平面 3-DOF 代码与旧环境命令的引用更新为当前统一路径/CLI，并在 `docs/fullscale/model_boundaries.md` 中显式列出各模型口径差异。
3. **有意不迁入（按用户明确决策）**：
   - 独立平面 3-DOF 仿真代码与测试（`sim/*`）；
   - 原 Drive `outputs/` 下的历史静态图片、PDF、GIF 与 JSON 仅作参考，不纳入 Git 追踪；本地重跑产物统一输出到 `.gitignore` 忽略的 `outputs/fullscale/`。
4. **原始环境与依赖去重**：
   - 源 `pyproject.toml` 中的 `maniplot @ git+https://github.com/langxin11/maniplot.git` 不再作为硬性 Git URL 依赖，统一复用并补齐 `src/towercatch/_maniplot.py`（补齐 `get_figsize` 与 `plot_3d_trajectory` 兼容回退）。
   - `cvxpy`、`clarabel` 归入 `[project.optional-dependencies].fullscale`；`imageio` 归入 `[project.optional-dependencies].media`；现有代码已隐式使用的 `pillow>=10` 显式补入核心依赖。

## 待核验外部事实说明

- `docs/fullscale/03_flight_history_and_issues.md` 完整保留了源调研档案中截至 2026 年 11 月 Flight 15（含 B22 自动放弃与 Ship 42 首抓）的历史表述；本次仓库整合未对其中 Flight 12–15 的外部真实发射记录做联网二次核验，引用前建议结合公开官方发布逐条复核。
- `docs/fullscale/04_6dof_convex_mujoco_guide.md` 第 5 节的 5 项外部社区 3D 模型资源登记详见 [third_party_assets.md](third_party_assets.md)。
