# 外部社区 Starship / Mechazilla 3D 模型许可核验登记

本清单对应 [docs/fullscale/04_6dof_convex_mujoco_guide.md](../../docs/fullscale/04_6dof_convex_mujoco_guide.md#5-开源航天社区-starship--super-heavy--mechazilla-3d-精模资源与导入规范) 中引用的外部社区 3D 资源，**本仓库未包含或再分发下述任何第三方美术资产**；当前 `simulation/mjcf/fullscale/` 内的 2 个 STL 网格与 6 张贴图全部由 [`src/towercatch/fullscale/visual_assets.py`](../../src/towercatch/fullscale/visual_assets.py) 程序化生成。

| 资产来源 | 链接 | 原档案记录许可 | 再分发边界与注意事项 |
| :--- | :--- | :--- | :--- |
| SAMCG14 / StarshipLaunchExpansion | https://github.com/SAMCG14/StarshipLaunchExpansion | MIT | 引入前需核对上游 `LICENSE` 与具体 commit SHA 并保留版权声明 |
| Anubiz3D — Orbital Launch Tower Mechazilla (#151408) | https://www.printables.com/model/151408-spacex-starship-orbital-lauch-tower-mechazilla-wit | Printables 免费下载（CC 非商业系列） | 存在非商业（NC）及可能的 ShareAlike 限制，切勿直接并入开源/商业分发包 |
| Clarence365 — Starship Block 3 & S24 + B7 V4 | https://sketchfab.com/3d-models/spacex-starship-block-3-6f6c6f88a3eb4b4d822fdca66733fbb2 | CC-BY 4.0 | 若本地引入并在公开发布中展示，须完整署名原作者并注明是否减面修改 |
| Josefson — 1:144 Starship & OLIT (#745422) / Block 2 (#1215879) | https://www.printables.com/model/745422-spacex-starship-and-orbital-launch-tower-1144-scal | Printables 免费下载 | 实际下载时须核对页面标明的具体 CC 条款，勿默认可再分发 |
| Kari1407 / Starship-Expansion-Project | https://github.com/Kari1407/Starship-Expansion-Project | 代码 GPL；美术资产 All Rights Reserved | **禁止**将美术资产提交至仓库或再分发，仅限个人本地研究参考 |
