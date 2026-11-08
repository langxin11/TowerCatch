# 怎样检查壳体夹持仿真

以下命令从项目根目录运行，适用于早期 MuJoCo 夹持模型。检查当前双接头落座几何请使用 [CAD 装配说明](04_text2cad_workflow.md)。

| 想检查什么 | 命令 | 看哪些结果 |
| --- | --- | --- |
| 装配是否有初始穿透 | `uv run towercatch preflight` | 张开与平行姿态的间隙、接触点位置、关节方向 |
| 闭合时两侧传感器有无响应 | `uv run pytest -q tests/test_mujoco_smoke.py` | 初始无接触、正力矩使双臂张开、闭合后两侧读数为正 |
| 偏心或软接触如何改变冲击 | `uv run python scripts/run_benchmarks.py` | 首次触碰时间差、峰值法向力、力上升率和峰值力矩 |
| 结果对时间步长是否敏感 | `uv run towercatch sweep --param model.timestep_s --values 0.004 0.002 0.001` | 对比各步长的接触时刻、峰值力和末端滑移 |

单次运行的 `summary.json` 提供峰值力矩和力矩饱和时间占比。阅读 `held_at_end`（末端保持）时，还要核对实际卸载比例、是否触地、末段滑移速度和试验时长。`transfer_fraction=0` 表示吊绳承担全部重量；正的卸载设定仍要用实际张力验证载荷是否转移。

单臂压向固定圆柱的静态接触试验，以及带下降轨迹、吊绳摆动和横向扰动的试验，均有待建立。
