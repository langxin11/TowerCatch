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
