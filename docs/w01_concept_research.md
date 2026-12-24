# W1 概念研究：MJCF、驱动、接触与可复现记录

**资料访问日期：2026-12-24。** 本文是基于 MuJoCo 官方文档和原始论文的概念研究笔记，不是实验结果。项目于 **2026-12-24 提前执行 W1**，原定的 2026-12-28—2027-01-03 仅作日程参考。本文解释两个教学模型 `assets/mjcf/joint_motor.xml`、`assets/mjcf/sliding_block.xml` 及其配套实验。文中“接触力”均指物理引擎计算的代理信号，**不是**实际触觉传感器读数。MuJoCo 的核心设计背景可参看 Todorov、Erez、Tassa 的 [原始论文（IROS 2012，DOI: 10.1109/IROS.2012.6386109）](https://doi.org/10.1109/IROS.2012.6386109)。

## 1. MJCF 是一棵运动学树，不是一张零件清单

MJCF 以 `<mujoco>` 为根，`<worldbody>` 是世界坐标系的根节点；其下嵌套的 `<body>` 形成父子运动学树。`joint` 写在**子 body 内**，表示这个 body 相对父 body 拥有哪些自由度；没有 joint 时，子 body 焊接在父 body 上。`geom` 固定在所属 body 的局部坐标系中，定义形状、碰撞、外观；在适用的编译设置下也能参与质量/惯量推算。`camera`、`light` 可同样附着在树上。模型的驱动器在树外的 `<actuator>` 段定义并引用 joint 等传动对象。[官方 Modeling：Kinematic tree](https://mujoco.readthedocs.io/en/stable/modeling.html#kinematic-tree) · [MJCF Reference](https://mujoco.readthedocs.io/en/stable/XMLreference.html)

- `joint_motor.xml`：`carriage` 中的 `slider` 是沿局部 x 轴的平移关节；`carriage_geom` 随该 body 运动；`drive` 电机引用 `slider`。它是**关节驱动**教学例子，不是夹爪。
- `sliding_block.xml`：`ground` 是世界根节点上的静止平面；`block` 内的 `<freejoint>` 允许自由刚体运动；`block_geom` 是有质量的盒子。这里还没有机械臂或夹爪。
- 自由关节的姿态用四元数表示，因此含 free/ball joint 时，`qpos` 与 `qvel` 的维数不一定相同，不能按“每个位置元素对应一个速度元素”硬编码索引。`<freejoint>` 特别避免继承普通 joint 的刚度、阻尼等默认值。[MJCF：joint](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-joint) · [MJCF：freejoint](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-freejoint)

### 默认值、继承和编译后的模型

MJCF 不要求把每个属性都写出：未显式指定的属性取内置默认值，或由 `<default class="…">`、`childclass` 继承；显式属性覆盖默认。模型编译为 `MjModel` 后，运行时使用的是**已展开并编译的参数**，不能仅凭 XML 中省略某字段就推断其值为零。例如普通 joint 的默认类型是 `hinge`；`geom` 的默认形状是 `sphere`，但其有效尺寸仍必须满足模型约束。当前项目为了教学而显式给出关键的 `timestep`、`gravity`、质量和摩擦，并使用 `<freejoint>` 降低继承行为造成的歧义。以后加入 `<default>` 时，应核对编译后的 `model` 实际参数。[官方 Default settings](https://mujoco.readthedocs.io/en/stable/modeling.html#default-settings) · [MJCF：joint/geom](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-joint)

## 2. “施加力”和“要求位置/速度”不是一回事

MuJoCo 的 `data.ctrl` 是传给 actuator 的控制输入，**其意义由 actuator 类型决定**；它不是通用的关节目标位置。当前 `joint_motor.xml` 的 `<motor joint="slider" ctrlrange="-1 1"/>` 是直接驱动器，脚本在 `run_joint_motor()` 中给出一段非零 `data.ctrl[0]`，再观察关节位置、速度和 `data.actuator_force[0]`。对这个单滑动关节/默认传动设置，可把输入理解为受限的驱动力；换成其他传动比或 actuator 结构后，不能继续把 `ctrl` 数字直接当作牛顿值。[MJCF：motor](https://mujoco.readthedocs.io/en/stable/XMLreference.html#actuator-motor) · [Computation：Actuation model](https://mujoco.readthedocs.io/en/stable/computation/#actuation-model)

若以后需要伺服控制，应明确建模：`<position>` 将 `ctrl` 解释为位置设定值，以位置误差产生力；`<velocity>` 将 `ctrl` 解释为速度设定值，以速度误差产生力。对简单单轴传动，它们分别近似于 P/PD 位置伺服与速度反馈伺服，但本质仍是**力的计算**，不是瞬间把 `qpos` 或 `qvel` 改成目标值。`ctrlrange` 限制输入；`forcerange` 限制输出力，二者不是一回事。MuJoCo 当前编译器的 `autolimits` 默认可根据给出的 range 推断相应 `…limited` 属性，但未来跨版本或复杂模型仍宜检查编译后的值。[MJCF：position](https://mujoco.readthedocs.io/en/stable/XMLreference.html#actuator-position) · [MJCF：velocity](https://mujoco.readthedocs.io/en/stable/XMLreference.html#actuator-velocity) · [MJCF：compiler](https://mujoco.readthedocs.io/en/stable/XMLreference.html#compiler)

`sliding_block.xml` 没有 actuator。`run_sliding_block()` 对 `data.xfrc_applied[block_id, 0]` 写入水平笛卡尔力；官方把 `xfrc_applied` 定义为作用于 body 质心的笛卡尔力/力矩输入。这和对关节电机写 `data.ctrl` 不同；它更适合作为受控“推块”物理实验，而非机器人抓取演示。记录中应把这个输入与 `actuator_force` 分列，避免混淆。[官方 Simulation：User inputs](https://mujoco.readthedocs.io/en/stable/programming/simulation.html#user-inputs)

## 3. 仿真时间步与数据采样必须对齐

`<option timestep="0.002"/>` 表示数值积分步长为 0.002 s；名义上 1.2 s 对应 600 步。它控制精度/稳定性与计算成本的权衡，**不是**视频帧率，也不保证每一步在墙钟时间内恰好耗时 2 ms。时间步、积分器、接触求解设置改变，都可能改变轨迹，应作为实验配置保存。[MJCF：option/timestep](https://mujoco.readthedocs.io/en/stable/XMLreference.html#option)

官方说明 `mj_step` 会先执行前向动力学（包括碰撞/接触计算），再把状态和 `data.time` 数值积分到下一步。这意味着：如果在 `mj_step` 之后立即把新 `time/qpos` 与现有 `data.contact` 合并记录，而不重新计算，接触派生量可能仍属于**积分前**状态。当前 `run_sliding_block()` 和 `run_joint_feedback()` 在采样点采用“`mj_step` → `mj_forward` → 记录”约定，重新计算积分后状态的接触/派生量；`run_w1_suite.py` 的自由落体接触边界实验可用于检查时间戳。后续增加控制器回调或改变积分器时仍需复核这一约定。[官方 Simulation：Simulation loop](https://mujoco.readthedocs.io/en/stable/programming/simulation.html#simulation-loop) · [Forward dynamics](https://mujoco.readthedocs.io/en/stable/programming/simulation.html#forward-dynamics)

如果以后控制器需要**当前时刻**的接触信息，不能简单在调用 `mj_step` 之前读取上一步留下的 `data.contact` 当作实时反馈。官方提供控制回调；对于非 RK4 的单步积分器，亦介绍 `mj_step1`/`mj_step2` 分段步进。W1 暂无接触反馈控制，先把日志时序定义正确即可。[官方 Simulation：Simulation loop](https://mujoco.readthedocs.io/en/stable/programming/simulation.html#simulation-loop)

## 4. 接触与摩擦：参数、求解结果和传感器三层应分开

`geom friction="滑动 扭转 滚动"` 的三个数分别对应切平面两个方向共享的滑动摩擦、绕接触法向的扭转摩擦、绕切平面轴的滚动摩擦。动态接触的 `condim` 可为 1/3/4/6；默认 3 包含法向约束与两个切向摩擦维度。`data.ncon` 是当前检测到的接触数量，**不是**抓取成功标志，也不保证每个接触都具有显著法向力。[MJCF：geom](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-geom) · [Computation：Contact](https://mujoco.readthedocs.io/en/stable/computation/#contact)

接触由两个 geom 共同生成，不能机械地把它们 XML 里的摩擦系数取算术平均。官方规则：若一方 `priority` 更高，其摩擦参数用于接触；优先级相同才按全局 `option/fricmix` 做逐分量混合（默认 `max`）。本项目 `block_geom` 的优先级 1 高于 `ground` 的 0，因此 `run_sliding_block()` 修改 `model.geom_friction[block_geom_id, 0]` 时，是在改变两者接触所用的滑动摩擦参数。若未来改动 `priority`、显式 `<contact><pair>` 或 `fricmix`，这个结论要重新检查。[官方 Modeling：Contact parameters](https://mujoco.readthedocs.io/en/stable/modeling.html#contact-parameters)

MuJoCo 的接触是数值物理模型而非完美刚体/实物的复制，接触求解与软约束会影响细节。W1 的“摩擦升高→某次滑块位移变化”只能作为**该模型/该参数**下的现象，不能外推为现实物体或后续抓取任务的性能。[Computation：Physical realism and soft contacts](https://mujoco.readthedocs.io/en/stable/computation/#physical-realism-and-soft-contacts)

### 接触力的坐标系与聚合

`mj_contactForce(model, data, i, result)` 返回**第 i 个接触**的 6D 力/力矩，表达于该接触的局部接触坐标系。其局部 x 轴是接触法向，y/z 轴位于切平面；因此 `result[0]` 是局部法向力分量，`result[1:3]` 是两个局部切向分量。要比较滑动，应同时看运动学相对速度；仅由摩擦力大小不能断言“已滑移”。[API Functions：mj_contactForce](https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html#mj-contactforce) · [Computation：Contact](https://mujoco.readthedocs.io/en/stable/computation/#contact)

同一对 geom 可能产生多个接触点，各点的局部坐标轴可能不同。若需要真正的世界坐标系合力/力矩，须先处理每个接触的方向、作用点和力矩，再在统一坐标系下相加；**不能**直接把不同点的有符号 `result[1]` 相加。当前脚本筛选 `block_geom`—`ground`，累加法向分量以及切向二维分量的模长，这适合作为教学用的“接触强度”指标，但不等于净外力。CSV 字段应始终注明这一聚合约定与单位。[API Types：contact/frame](https://mujoco.readthedocs.io/en/stable/APIreference/APItypes.html) · [API Functions](https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html#mj-contactforce)

## 5. 数据记录与复现：从 W1 就建立约定

MuJoCo 官方 Python API 使用 `MjModel.from_xml_path` 加载模型、`MjData(model)` 创建状态、`mj_step` 推进。数据数组通常直接映射到引擎内存；把 `data.qpos`、`data.body(...).xpos` 等数组视图直接放进列表，后续步进会**原地改变旧记录**。逐行转为标量，或显式 `.copy()`，再写 CSV/JSON。现有 W1 脚本的核心列已转换为 Python 浮点数，避免了该类视图陷阱。[官方 Python：Model/Data 与数组语义](https://mujoco.readthedocs.io/en/stable/python.html)

最小可复现记录应包含：① 源 XML 与修改后的有效参数（尤其运行时改写的摩擦值），② MuJoCo/Python/依赖版本，③ 初始状态与任何随机种子，④ 仿真时间步、总步数、施力/控制的时序，⑤ 每列的单位、坐标系与采样时点，⑥ 原始轨迹及分析脚本。若以后有随机初始条件，既要记录种子，也应保存具体抽样参数；单次确定性 W1 实验不能当作统计泛化结果。[官方 Simulation：Integration state / State manipulation](https://mujoco.readthedocs.io/en/stable/programming/simulation.html#integration-state) · [Computation：Reproducibility](https://mujoco.readthedocs.io/en/stable/computation/#reproducibility)

官方称同一版本、同一架构且完整积分状态一致时，仿真可重现；但**跨版本或跨操作系统不保证逐位相同**，接触系统也可能放大微小数值差异。记录 `uv.lock`/依赖版本、环境信息和机器条件，比只写“随机种子已固定”更可靠。对于未来从非初始状态续跑，若要求逐位一致，还要考虑完整积分状态（包括求解器 warmstart 量）；仅保存 `qpos/qvel` 不一定够。[Computation：Reproducibility](https://mujoco.readthedocs.io/en/stable/computation/#reproducibility) · [Simulation：Integration state](https://mujoco.readthedocs.io/en/stable/programming/simulation.html#integration-state)

## 6. 概念 → 本仓库实验映射

| 要验证的概念 | 现有模型/入口 | 应读的记录 | 解释边界 |
| --- | --- | --- | --- |
| joint + motor 产生运动 | `joint_motor.xml`、`run_joint_motor()` | `joint_position_m`、`joint_velocity_m_s`、`motor_force_n` | 仅单轴关节，不代表机械臂完整控制 |
| Python 位置/速度反馈律 | `run_joint_feedback()`、`run_w1_suite.py` | 目标、实测量、误差、控制命令、驱动力 | 沿用 `<motor>` 力驱动；不是换用 `<position>`/`<velocity>` actuator |
| 自由刚体与重力/平面接触 | `sliding_block.xml`、`run_sliding_block()` | `z_m`、`contact_count`、法向接触代理量 | `contact_count>0` 不能自动推断稳定抓取 |
| 首次接触与碰撞前后状态 | `run_w1_suite.py` 的无外力落体 | `drop_contact.csv`、首次接触前后垂直速度和接触距离 | 是模拟碰撞，不是硬件测量；首次检测时间受步长与判据影响 |
| 施力与摩擦参数对轨迹的影响 | `run_sliding_block(friction=…)`、`run_friction_sweep.py` | 每条件 CSV 与 JSON、位移曲线 | 当前单次确定性条件，不是统计评估 |
| 时间步、坐标与采样 | 两份 XML、`w1_simulation.py` | `time_s`、位移/速度、接触分量 | 代码已用步后 `mj_forward` 对齐；改变步进方式仍须复核 |
| 同条件重放 | `run_w1_suite.py` 的三次重放 | `replay_1/2/3.csv` 与差值汇总 | 精确一致只验证同环境确定性，不是统计独立重复或跨平台保证 |
| 自动化复现 | `smoke_test.py`、`tests/test_w1_simulation.py` | 测试结果、环境版本、命令 | 测试通过只证明所断言的功能，不证明真实触觉性能 |

## 7. 常见误区与后续待验证问题

**常见误区**

1. 把 `<motor>` 的 `ctrl` 当成位置目标，或把 `xfrc_applied` 当成 actuator 输出。
2. 以为 XML 省略某属性就代表数值 0，忽略默认类和编译器推断。
3. 以为 `geom` 的盒子 `size="0.04 0.04 0.04"` 指完整边长；在 MJCF 中盒子的 `size` 指半边长。[MJCF：geom size](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-geom)
4. 把 `data.ncon>0`、模拟接触力或渲染截图称作真实触觉验证。
5. 不区分接触局部轴与世界轴，或把多个接触的切向有符号分量直接求和。
6. 把测试集中得到的单次位移差异解释为“抓取控制器已改进”；目前还没有夹爪、控制器对照或重复统计。

**待验证，不预设答案**

- 当前步后 `mj_forward` 使接触与 `time/xpos` 对应同一步后状态；若改为步前采样、分段步进或 RK4，首次接触的边界时间戳和接触力曲线会如何变化？
- 当前记录的 `normal_force_n` 与 `tangential_force_n` 是各接触点幅值之和；若转换到世界系再求净力，差异有多大？应通过接触方向与作用点检查。
- 降低/提高时间步或改变接触求解精度后，摩擦扫描的位移排序与具体数值是否稳定？
- 未来构建双指夹爪时，怎样为“相对切向运动持续超过阈值”定义滑移标签，同时避免用预测目标泄漏未来信息？
- 当前模型只测试了固定初始状态；增加质量、接触初始姿态与施力时序扰动后，哪些结论仍保持？

## 资料索引（均于 2026-12-24 访问）

1. [MuJoCo 官方 Modeling：运动学树、默认设置、接触参数](https://mujoco.readthedocs.io/en/stable/modeling.html)。
2. [MuJoCo 官方 MJCF Reference：元素、属性及默认值](https://mujoco.readthedocs.io/en/stable/XMLreference.html)。
3. [MuJoCo 官方 Python bindings：加载、步进、数组内存语义](https://mujoco.readthedocs.io/en/stable/python.html)。
4. [MuJoCo 官方 Programming/Simulation：状态、控制与步进时序](https://mujoco.readthedocs.io/en/stable/programming/simulation.html)。
5. [MuJoCo 官方 Computation：软接触、接触坐标系、复现条件](https://mujoco.readthedocs.io/en/stable/computation/)。
6. [MuJoCo 官方 API Types](https://mujoco.readthedocs.io/en/stable/APIreference/APItypes.html) 与 [API Functions](https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html)。
7. [Todorov, Erez & Tassa (2012), *MuJoCo: A physics engine for model-based control*, IROS，DOI: 10.1109/IROS.2012.6386109](https://doi.org/10.1109/IROS.2012.6386109)。
