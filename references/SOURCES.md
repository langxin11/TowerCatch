# 参考资料与设计依据

TowerCatch 借鉴塔架双臂捕获构型，采用实验台尺度的平底支脚—顶轨承载方案。项目尺寸、材料和控制参数是本项目设定，不能当作 SpaceX 的公开设计数据。

## 任务与影像

- [SpaceX Flight 5](https://www.spacex.com/launches/starship-flight-5)：官方任务背景与捕获影像。
- [SpaceX Flight 6](https://www.spacex.com/launches/starship-flight-6)：未实施塔架捕获的任务背景。
- [John Kraus Flight 5 图库](https://www.johnkrausphotos.com/Galleries/Launches/Starship-Flight-5/)：观察机构外部关系，使用照片前核对授权。

影像适合理解进近、接触和载荷转移的顺序，不宜直接确定销轴尺寸、材料、液压回路、缓冲行程或安全门限。量化使用需记录原始出处、标定方法和误差范围。图片使用说明见 [图片来源](IMAGE_CREDITS.md)。

## 接触与缓冲

初步估算可从相对动能 $E_k=\tfrac12 m_{eff}v^2$ 开始。若缓冲行程为 $s$，仅由动能得到的平均缓冲力约为 $E_k/s$；竖直下沉还需计入重力、残余推力和机构运动。峰值力取决于刚度、阻尼及接触历程，不能由平均力直接确定。

旧横销方案的圆柱—平轨赫兹接触估算可参考 K. L. Johnson, *Contact Mechanics*, Cambridge University Press, 1985。当前平底圆柱支脚的端面承压不适用该线接触近似。该估算不能覆盖边缘接触、销轴弯曲、塑性压痕或软垫大变形。材料模量、恢复系数和摩擦系数应来自具体牌号的数据表或试验，并记录加载条件。

MuJoCo 的 `condim`、`solref`、`solimp` 是接触约束设置，不能直接替代材料参数。调参时同时检查穿透量、力峰值、反弹及时间步长敏感性；定义和限制见 [MuJoCo 文档](https://mujoco.readthedocs.io/)。

## 柔顺控制

阻抗控制由运动误差生成力或力矩指令；导纳控制由测得的力生成位置或速度修正。选型需要结合执行器、传感器、带宽和延迟，当前行为以控制代码与配置为准。

- Neville Hogan (1985), *Impedance Control: An Approach to Manipulation*, Parts I–III，ASME Journal of Dynamic Systems, Measurement, and Control：阻抗控制基本概念。
- Daniel E. Whitney (1987), *Historical Perspective and State of the Art in Robot Force Control*, IJRR 6(1), 3–14：力控制与被动柔顺背景。
- Alin Albu-Schäffer, Christian Ott, Gerd Hirzinger (2007), *A Unified Passivity-Based Control Framework for Position, Torque and Impedance Control of Flexible Joint Robots*, IJRR 26(1), 23–39：柔性关节机器人的无源性控制。
- Siciliano 与 Khatib 编 (2016), *Springer Handbook of Robotics*，第 2 版：力与柔顺控制参考。

增加虚拟阻尼不等于已证明接触稳定。验证应覆盖单侧先接触、落点偏移、初速度变化、滤波延迟、执行器饱和与传感异常。能量罐或控制屏障函数的理论保证具有模型和可行性条件，不能直接作为本项目能力声明。

## 四旋翼飞控、负载携行与空中物理交互

### SE(3) 几何控制与微分平坦轨迹规划

以上三篇已共同作为[四旋翼接载仿真模块](../src/towercatch/rail/drone_catch.py)及 [flight 模块](../src/towercatch/flight/__init__.py)中计及旋翼阻力的微分平坦 $\mathrm{SE}(3)$ 几何控制器的理论依据（七次 Minimum-Snap 轨迹 + 含平面线性旋翼阻力 $d_\perp = 0.18\text{ s}^{-1}$ 的微分平坦前馈 + 含陀螺补偿与复合惯量角加速度前馈的 $\mathrm{SE}(3)$ 几何控制器）：

- Taeyoung Lee, Melvin Leok, N. Harris McClamroch (2010), *Geometric Tracking Control of a Quadrotor UAV on SE(3)*, IEEE CDC, 5420–5425（[DOI: 10.1109/CDC.2010.5717652](https://doi.org/10.1109/CDC.2010.5717652)，[arXiv:1003.2005](https://arxiv.org/abs/1003.2005)）：[四旋翼接载仿真模块](../src/towercatch/rail/drone_catch.py)中期望正交姿态构造、$\mathrm{SO}(3)$ 姿态误差 $\mathbf{e}_R$、角速度误差 $\mathbf{e}_\omega$、陀螺耦合前馈 $\boldsymbol{\omega}\times\mathbf{J}_{\mathrm{com}}\boldsymbol{\omega}$ 与复合惯量角加速度前馈的理论原型。
- Daniel Mellinger, Vijay Kumar (2011), *Minimum Snap Trajectory Generation and Control for Quadrotors*, IEEE ICRA, 2520–2525（[DOI: 10.1109/ICRA.2011.5980409](https://doi.org/10.1109/ICRA.2011.5980409)）：基于 $(x, y, z, \psi)$ 微分平坦性的七次 Minimum-Snap 连续轨迹生成与高阶状态参考。
- Matthias Faessler, Antonio Franchi, Davide Scaramuzza (2018), *Differential Flatness of Quadrotor Dynamics Subject to Rotor Drag for Accurate Tracking of High-Speed Trajectories*, IEEE RA-L 3(2), 620–626（[DOI: 10.1109/LRA.2017.2776353](https://doi.org/10.1109/LRA.2017.2776353)）：MuJoCo 动力学中已引入等效平面线性旋翼阻力（`ROTOR_DRAG_COEFF = 0.18` $\text{s}^{-1}$），控制器同步使用其解析微分平坦映射求取 $(\mathbf{R}_d, \boldsymbol{\omega}_d, \dot{\boldsymbol{\omega}}_d)$。

### 偏心刚性负载、执行器动态与抗风扰控制

- Daniel Mellinger, Quentin Lindsey, Michael Shomin, Vijay Kumar (2011), *Design, Modeling, Estimation and Control for Aerial Grasping and Manipulation*, IEEE/RSJ IROS, 2668–2673（[DOI: 10.1109/IROS.2011.6094871](https://doi.org/10.1109/IROS.2011.6094871)）：刚性固连偏心负载后的组合体质心偏移、惯量变化建模与在线参数修正。
- Farhad A. Goodarzi, Daewon Lee, Taeyoung Lee (2015), *Geometric Adaptive Tracking Control of a Quadrotor Unmanned Aerial Vehicle on SE(3) for Agile Maneuvers*, ASME Journal of Dynamic Systems, Measurement, and Control 137(9), 091007（[DOI: 10.1115/1.4030419](https://doi.org/10.1115/1.4030419)）：流形保持的几何自适应跟踪控制，[flight 模块](../src/towercatch/flight/controller.py)已实现该复合误差自适应补偿律用于受扰对比基准（`Case_6_Disturbed_AdaptiveSE3`）。
- Ezra Tal, Sertac Karaman (2021), *Accurate Tracking of Aggressive Quadrotor Trajectories Using Incremental Nonlinear Dynamic Inversion and Differential Flatness*, IEEE T-CST 29(3), 1203–1218（[DOI: 10.1109/TCST.2020.3001117](https://doi.org/10.1109/TCST.2020.3001117)）：结合电机一阶转速延迟与角加速度反馈的增量非线性动态逆（INDI）抗风扰控制。
- Drew Hanover, Philipp Foehn, Sihao Sun, Elia Kaufmann, Davide Scaramuzza (2022), *Performance, Precision, and Payloads: Adaptive Nonlinear MPC for Quadrotors*, IEEE RA-L 7(2), 690–697（[DOI: 10.1109/LRA.2021.3131690](https://doi.org/10.1109/LRA.2021.3131690)，[arXiv:2109.04210](https://arxiv.org/abs/2109.04210)）：$\mathcal{L}_1$ 自适应扰动估计与非线性模型预测控制，显式处理单桨推力饱和、倾角安全约束及挂载/卸载载荷突变。

### 空中物理交互、接触过渡与回收制导对标

- Aníbal Ollero, Marco Tognon, Alejandro Suárez, Dongjun Lee, Antonio Franchi (2022), *Past, Present, and Future of Aerial Robotic Manipulators*, IEEE T-RO 38(1), 626–645（[DOI: 10.1109/TRO.2021.3084395](https://doi.org/10.1109/TRO.2021.3084395)）；以及 Fabio Ruggiero, Vincenzo Lippiello, Aníbal Ollero (2018), *Aerial Manipulation: A Literature Review*, IEEE RA-L 3(3), 1957–1964（[DOI: 10.1109/LRA.2018.2808541](https://doi.org/10.1109/LRA.2018.2808541)）：自由飞行至刚性环境接触过渡、无源性与空中力/阻抗交互综述。
- Teodor Tomić, Christian Ott, Sami Haddadin (2017), *External Wrench Estimation, Collision Detection, and Reflex Reaction for Flying Robots*, IEEE T-RO 33(6), 1467–1482（[DOI: 10.1109/TRO.2017.2750703](https://doi.org/10.1109/TRO.2017.2750703)）：基于广义动量的机载六维外力螺旋观测、碰撞检测与反射响应；[flight 模块](../src/towercatch/flight/controller.py)已在自由飞行受扰评测中实现其动量扰动观测前馈补偿（`Case_7_Disturbed_DOB_SE3`），后续可进一步用于无轨面力传感器条件下的落轨接触判别。
- Matteo Fumagalli, Roberto Naldi, Alessandro Macchelli, Raffaella Carloni, Stefano Stramigioli, Lorenzo Marconi (2012), *Modeling and Control of a Flying Robot for Contact Inspection*, IEEE/RSJ IROS, 3532–3537（[DOI: 10.1109/IROS.2012.6385917](https://doi.org/10.1109/IROS.2012.6385917)）；以及 Burak Yüksel, Cristian Secchi, Heinrich H. Bülthoff, Antonio Franchi (2019), *Aerial Physical Interaction via IDA-PBC*, IJRR 38(4), 403–421（[DOI: 10.1177/0278364919835605](https://doi.org/10.1177/0278364919835605)）：欠驱动飞行器与刚性支撑面停靠接触时的无源阻抗整形与柔顺载荷过渡。
- Koushil Sreenath, Taeyoung Lee, Vijay Kumar (2013), *Geometric Control and Differential Flatness of a Quadrotor UAV with a Cable-Suspended Load*, IEEE CDC, 2269–2274（[DOI: 10.1109/CDC.2013.6760219](https://doi.org/10.1109/CDC.2013.6760219)）：绳索吊挂负载（Slung Load）构型下的几何控制拓展参考。
- Behçet Açıkmeşe, Scott R. Ploen (2007), *Convex Programming Approach to Powered Descent Guidance for Mars Landing*, AIAA Journal of Guidance, Control, and Dynamics 30(5), 1353–1366（[DOI: 10.2514/1.27553](https://doi.org/10.2514/1.27553)）：无损凸化动力下降精确软着陆制导基准，用于区分四旋翼代飞实验台与推力矢量火箭末端回收制导的动力学机理。

当前[flight 模块](../src/towercatch/flight/__init__.py)已完成七次 Minimum-Snap 轨迹、计阻微分平坦 $\mathrm{SE}(3)$ 控制以及面向受扰自由飞行的几何自适应 $\mathrm{SE}(3)$ 与广义动量扰动观测（DOB）对比实现；而在落轨接载主线 [drone_catch.py](../src/towercatch/rail/drone_catch.py) 中仍采用名义计阻平坦 $\mathrm{SE}(3)$、理想瞬时推力源及双轨支承力门限触发的开环推力衰减，尚未将电机一阶转速滞后、随机阵风 INDI / $\mathcal{L}_1$-NMPC 或基于动量观测的无源接触阻抗卸载接入塔架捕获闭环。列出上述文献用于指导后续迭代改进，不代表实机或落轨主线已具备无传感器接触稳定保证。

## 缩比局限

设长度比为 $\lambda=L_m/L_p$。在同重力、同密度并保持 $v/\sqrt{gL}$ 相同的条件下，速度和时间比例为 $\lambda^{1/2}$，质量和力为 $\lambda^3$，力矩和能量为 $\lambda^4$。

这不能同时保证弹性、气动与控制相似。壁厚和衬垫受加工限制；同材料不满足全部弹性缩比要求；控制延迟和噪声需单独评估。应直接记录台架质量、惯量、初速度、接触刚度和缓冲行程，不凭未经核验的原型数据反推对应工况。

## 专利、标准与工具

- [NASA Technical Reports Server](https://ntrs.nasa.gov/)：检索 landing dynamics、impact attenuation、ground support equipment。
- [NASA 技术标准](https://standards.nasa.gov/)：确认标准名称、版本与适用范围；采用要求时记录条款及验证方式。
- [Google Patents](https://patents.google.com/)：初步查找塔式回收、移动抱臂和缓冲机构；正式判断需核对官方专利记录。
- [CadQuery 文档](https://cadquery.readthedocs.io/)：本项目 CAD 建模工具。
- [uv 文档](https://docs.astral.sh/uv/)：Python 环境管理。

本索引不构成专利检索结论或标准符合性声明。结构安全系数需要根据实际载荷、失效模式及适用规范确定。
