# 现有 MuJoCo 模型说明

`simulation/mjcf/towercatch_minimal.xml` 是壳体摩擦夹持模型：固定支座、两根独立旋转臂、侧向接触垫、自由圆柱箭体和地面。没有承力接头、顶轨、滑架升降、吊绳摆动或飞行控制。几何与关节方向见[几何与坐标](geometry_and_coordinates.md)。

## 动力学与驱动

默认时间步长 0.002 s，重力 (0,0,−9.81) m/s²，积分器 `implicitfast`，摩擦锥 `elliptic`。箭体质量 12 kg，惯量对角值 (4.05, 4.05, 0.094) kg·m²。每根臂梁质量 5 kg、垫质量 0.2 kg；关节附加惯量 0.02 kg·m²，阻尼 1 N·m·s/rad。

`motor_left` / `motor_right` 直接向关节施加力矩，控制范围与输出范围均为 ±120 N·m。这是仿真限值，未建电机电流环、温升、制动器或传动柔性。

## 接触与观测

接触默认 `condim=4`，摩擦参数 `0.8 0.01 0.001`，`solref="0.01 1"`，`solimp="0.95 0.99 0.001"`。这些参数未由材料试验标定。`configs/baseline.yaml` 中的 `contact.mu/solref/solimp` 可在运行时同时覆盖两块垫及箭体的对应参数；`model.timestep_s` 可覆盖步长。

| 观测量 | 获取方式与用途 |
| --- | --- |
| `q`、`dq` | 左右关节位置与速度传感器，供控制和记录 |
| `touch` | `touch_left/right` 对各自 site 区域内法向接触力的非负标量汇总；不是六维测力或压力分布 |
| `fn`、`ft` | 遍历垫与箭体的接触点，通过 `mj_contactForce` 分别累加法向力与切向力幅值；不提供完整世界系合力方向 |
| 箭体位置、四元数、线速度、角速度 | frame 传感器，供记录和指标计算 |
| `ground_contact` | 箭体与地面是否接触，用于识别地面托底 |

`src/towercatch/mujoco_plant.py` 每步施加力矩和吊载力，执行 `mj_step` 后用 `mj_forward` 更新当前状态的传感器读数。吊载只通过 `xfrc_applied` 在箭体质心施加竖直向上的力，没有水平约束或吊点偏心力矩。默认转移比例为零，即吊载承担全部重量；这类运行只能评价侧向接触，不能证明抱臂独立承重。

运行与验收方法见[验证计划](validation_plan.md)；当前接头与轨面落座动力学见[支脚落轨与四旋翼动力学](../03_rail_and_drone_dynamics.md)与[验证路线图](../04_validation_roadmap.md)。
