# W2 概念研究：从“能碰到”到可检验的两指抬升

> **资料访问日期：2026-12-25。** 原定 W2 为 2027-01-04—01-10；用户要求提前开展，以下内容是本次查证和实验设计依据，**不是未来日期的学习记录，也不预报尚未跑出的成功率**。术语 `PinchLift-v0` 是本项目的教学任务名，并不自动等于已实现 Gymnasium 注册环境。所有接触与力仅来自 MuJoCo 物理引擎，不是实物触觉测量。

## 0. 按原计划日期组织的概念阅读路线

下面的日期是**任务分组**，不是声称在未来当天完成了阅读。相关官方资料已于 **2026-12-25** 为提前执行查阅；实际实验进度、命令和结果另记在 [W2 分日计划与实做日志](w02_daily_plan_and_log.md)。每一天的“理解检查”是学习目标，不能拿答题清单代替亲自解释或仿真证据。

| 计划日 | 阅读重点与原始资料 | 在代码或数据中应回答的理解检查 |
| --- | --- | --- |
| 第 1 天 · 2027-01-04 | [MJCF 运动学树](https://mujoco.readthedocs.io/en/4.2.0/modeling.html#kinematic-tree)、[XML 的 `body/geom/freejoint`](https://mujoco.readthedocs.io/en/4.2.0/XMLreference.html) | 为什么盒子必须是独立自由体？`geom size` 为什么不能直接当物体全尺寸？桌面顶面、盒子中心与底部净空如何计算？ |
| 第 2 天 · 2027-01-05 | [XML 的 `joint`、`actuator/position` 与限幅](https://mujoco.readthedocs.io/en/4.2.0/XMLreference.html)、[执行器计算](https://mujoco.readthedocs.io/en/4.2.0/computation/#actuation-model) | 两个手指的局部关节轴分别指向哪里？同一闭合目标为何可以使手指相向运动？`ctrlrange` 与 `forcerange` 分别限制什么？ |
| 第 3 天 · 2027-01-06 | [仿真循环](https://mujoco.readthedocs.io/en/4.2.0/programming/simulation.html#simulation-loop)、[碰撞与接触计算](https://mujoco.readthedocs.io/en/4.2.0/computation/#collision-detection) | 四个阶段各以什么可观测状态切换？为何 `ncon>0` 不能证明双侧夹持？为何控制器不能直接给物体向上推力？ |
| 第 4 天 · 2027-01-07 | [reset/forward API](https://mujoco.readthedocs.io/en/4.2.0/APIreference/APIfunctions.html)、[仿真状态与控制](https://mujoco.readthedocs.io/en/4.2.0/programming/simulation.html#state-and-control) | reset 后哪些状态需要显式初始化并重新计算？成功是否要求保持窗口持续有效？不同失败标签如何做到互斥？ |
| 第 5 天 · 2027-01-08 | [可复现性](https://mujoco.readthedocs.io/en/4.2.0/computation/#reproducibility)、[Dex-Net 2.0 原论文](https://arxiv.org/abs/1703.09312)、[Ferrari–Canny 原论文](https://doi.org/10.1109/ROBOT.1992.219918)、[IPC-GraspSim 原论文](https://arxiv.org/abs/2111.01391) | 固定条件跑 10 次证明什么、不证明什么？扰动范围和种子为何必须预先写出？本项目与论文的评测对象有何不同？ |
| 第 6 天 · 2027-01-09 | [Python API 与渲染](https://mujoco.readthedocs.io/en/4.2.0/python.html)、[接触力 API](https://mujoco.readthedocs.io/en/4.2.0/APIreference/APIfunctions.html) | 图、CSV、视频能否对应到同一仿真时刻？接触力处于什么坐标系？哪些内容可以称实验结果，哪些只是学习推断？ |
| 第 7 天 · 2027-01-10 | 本人复核：重读本笔记、[W2 技术报告](../reports/weekly/week_02_technical_report.md)与完整数据（报告存在后再核对） | 不看代码能否解释关节轴、接触筛选、成功判据和一次失败？若不能，应在真实复核后记录疑问，而非提前填“掌握”。 |

**当前证据边界：** 概念资料于 2026-12-25 查证；同日的实际技术操作与正式结果另在[分日实做日志](w02_daily_plan_and_log.md)和[实验报告](../reports/weekly/week_02.md)记录。第 1—6 天是原计划任务分组，不是未来日期已经发生；第 7 天项目所有者本人复核仍未发生。

## 1. W1 与 W2 的技术断点

W1 的自由盒子是脚本直接对物体施加 `xfrc_applied` 水平推力，并与地面接触。这验证了动力学和记录流程，却**没有**验证机器人抓取。W2 要将控制对象换成夹爪机构：控制信号只施加到夹爪关节的执行器，物体只能通过指尖接触力离开桌面；如果程序在抬升阶段直接改写物体的 `qpos`、给它施加向上 `xfrc_applied`，或用不可见的约束把它绑在夹爪上，就不能把运动称为“由两指接触完成的抓取”。`MjModel` 描述模型，`MjData` 中的 `qpos/qvel/ctrl/contact` 描述一次运行状态；记录两者的相关信息才能复核此边界。[MuJoCo 仿真状态与控制](https://mujoco.readthedocs.io/en/4.2.0/programming/simulation.html#state-and-control) · [Python API](https://mujoco.readthedocs.io/en/4.2.0/python.html)

Dex-Net 2.0 研究使用合成点云、平行夹爪抓取和解析质量指标，后来还做了机器人实验；这提示“抓取是否稳健”需要明确评测对象与条件。**但该论文的指标/实机结果不能套用到本项目的一个 MuJoCo 教学模型**。本周先建立能复现、能失败的抬升任务，不做学习模型或宣称泛化。[Mahler 等，*Dex-Net 2.0*，2017，原论文](https://arxiv.org/abs/1703.09312)

### 原始研究补读：抓取质量与仿真到实物的边界

Ferrari 与 Canny 在 1992 年的 *Planning Optimal Grasps* 提出考虑**总指力**和**最大单指力**的抓取优化准则，在广义力空间形式化，并给出双颚、三颚夹爪的应用例子。就本项目的技术分析而言，必须把“能在一个方向把盒子提起来”与“有明确定义的多方向抓取质量”区分开来：当前 W2 只记录一个给定运动下的抬升/保持和接触事件，**未计算广义力空间中的抓取质量值或力闭合条件**；两侧 `contact=True` 也不自动证明力闭合。[Ferrari 与 Canny，*Planning Optimal Grasps*，ICRA 1992 原论文出版记录](https://doi.org/10.1109/ROBOT.1992.219918)。

Kim 等的 *IPC-GraspSim* 研究专门考察**平行夹爪柔性指垫**的接触和形变建模，并用实物抓取数据比较不同模型；其结果说明模型假设会影响从仿真预测实物抓取的可信度。对比可见，当前 MJCF 是刚性盒形指尖、单一物体和理想初始条件，没有指垫变形、真实相机/传感器误差或硬件标定。即便 MuJoCo 中稳定抬升，也不能由此推断实物成功，更不能把该论文的 F1、样本规模或计算代价写成自己的结果。[Kim 等，*IPC-GraspSim*，2021 提交、2022 修订的预印本](https://arxiv.org/abs/2111.01391)。

## 2. MJCF 运动学树：桌面、夹爪和物体各是什么

MJCF 的 `<worldbody>` 是世界根；嵌套 `<body>` 构成运动学树。无 joint 的 body 相对父体固定；滑动 joint 只允许沿指定轴的一个平移自由度；物体的 `<freejoint>` 允许三维平移及转动。`geom` 决定碰撞形状及可用于计算质量/惯量，盒子 `size` 是**半尺寸**。桌面几何若固定在 `worldbody` 上，桌面是静止的；指尖的碰撞 geom 应随对应手指 body 运动；物体应是独立自由体，而非夹爪 body 的子体，否则可能只是跟着父节点运动、并未被接触举起。[MJCF 运动学树](https://mujoco.readthedocs.io/en/4.2.0/modeling.html#kinematic-tree) · [XML Reference：body、joint、geom](https://mujoco.readthedocs.io/en/4.2.0/XMLreference.html)

本项目当前的简化平行夹爪用支架的 **`approach_x` 水平 slide joint** 从世界 `-x` 一侧接近、以独立的 **`lift_z` 竖直 slide joint** 抬升，再由左右两个横向 slide joint 使指尖相向闭合。接近阶段并非先下降夹爪。两个手指的局部 joint 轴方向、开口变量的符号和 joint limit 必须核对：看似对称的 XML 如果两个轴同向，给相同位置目标可能使两指一起平移而不是闭合。控制与评测应按**具名 joint / actuator / geom ID** 读取，而不要假定数组索引永远不变；扩展模型时尤其重要。[MJCF：joint](https://mujoco.readthedocs.io/en/4.2.0/XMLreference.html#body-joint) · [MuJoCo Python：named access](https://mujoco.readthedocs.io/en/4.2.0/python.html)

### 坐标与几何校验

- 定义世界 `+z` 为上、桌面顶面高度 `z_table_top`、物体半高 `h_object`。初始无穿透放置通常要求物体中心约在 `z_table_top+h_object`，而不是等于桌面顶面；真正的离桌净空应由物体**底部**高度减去桌面顶面计算。
- 记录左右指尖内表面的世界位置、物体中心/姿态、开口距离及物体底部净空。只有 `data.xpos` 不足以说明盒子具体表面与指尖的几何关系；必要时用 geom 姿态/接触点检查。
- 不应把渲染画面的投影距离当成三维碰撞距离。相机角度可以造成视觉重叠，但动力学接触必须从真实的物体—指尖 geom pair 检查。[MJCF：geom](https://mujoco.readthedocs.io/en/4.2.0/XMLreference.html#body-geom) · [API Types：contact](https://mujoco.readthedocs.io/en/4.2.0/APIreference/APItypes.html)

## 3. 执行器：位置目标、力限与“瞬间移动”的区别

MuJoCo 的 `<motor>` 是直接驱动器，`data.ctrl` 对应其控制输入；`<position>` 是位置伺服，控制输入是位置设定值，按 `kp`（以及可选 `kv`）形成力。`ctrlrange` 限制**输入目标/命令范围**；`forcerange` 限制**执行器输出力范围**，两者不能混淆。对平移关节，位置目标单位是 m，力单位是 N。若采用 Python PD/P 控制而继续使用 `<motor>`，应直接写明这与 MJCF 内置 `<position>` 不同，记录控制律、增益及饱和范围。[XML Reference：motor 与 position](https://mujoco.readthedocs.io/en/4.2.0/XMLreference.html#actuator-position) · [Computation：Actuation](https://mujoco.readthedocs.io/en/4.2.0/computation/#actuation-model)

**设计检查：** 闭合动作必须由手指关节的受限执行器完成，抬升由支架关节的受限执行器完成。每步同时保存指令目标、实际 joint `qpos/qvel`、执行器输出力和物体位姿。位置伺服会对误差施力，并不把状态瞬间设为目标；接触反力可能让指尖达不到给定目标。若只有 `ctrlrange` 而没有 `forcerange`，位置增益大时可能输出过大的力；即便增加输出力限，也不能把该数值直接等同于夹持接触法向力，因为关节传动、姿态、摩擦和动态接触会影响最终接触力。[XML Reference：`forcerange`、`kp`、`kv`](https://mujoco.readthedocs.io/en/4.2.0/XMLreference.html#actuator-position)

## 4. 碰撞过滤、接触与摩擦：如何证明两根手指抓住物体

几何体的 `contype` 与 `conaffinity` 是按位的碰撞过滤条件；两者任一方向具有公共启用位，才可能产生动态候选接触。建立夹爪时可能想禁用支架自碰撞，但**不能顺手禁用手指—物体**接触。如果用显式 `<contact><pair>`，该 pair 会直接给出接触参数，不能继续只依据两个 geom 的摩擦属性推断。对动态生成的 pair，接触参数受两 geom 的 `priority`、混合规则影响；后续讨论摩擦变化时应记录实际 pair 参数。[XML Reference：`contype/conaffinity`](https://mujoco.readthedocs.io/en/4.2.0/XMLreference.html#body-geom) · [Modeling：Contact parameters](https://mujoco.readthedocs.io/en/4.2.0/modeling.html#contact-parameters)

在 `data.contact` 中，过滤指尖与物体的 geom ID **成对**统计左指—物体、右指—物体，而不是只看全场 `data.ncon>0`。后者可能仅表示物体仍在桌面上。MuJoCo 的 `condim=3` 具有法向和两个切向摩擦维度；`mj_contactForce` 输出的是每个接触点**局部接触坐标系**下的力/力矩，不能直接把不同点的有符号切向分量求和称世界系净力。若需精确受力平衡，应先做坐标变换并明确力作用对象。接触数量和接触力仍只是**仿真接触信号**，不是物理触觉阵列的读数。[XML Reference：`condim`、friction](https://mujoco.readthedocs.io/en/4.2.0/XMLreference.html#body-geom) · [API Functions：`mj_contactForce`](https://mujoco.readthedocs.io/en/4.2.0/APIreference/APIfunctions.html)

**只用于初步量级判断的理想近似：** 如果两侧手指各施加大小近似相同的法向力 `N`，接触的滑动摩擦系数约为 `μ`，且竖直承重仅靠两侧库仑静摩擦，则匀速提升需约 `2μN ≥ mg`。所以每指 `N ≥ mg/(2μ)` 只是理想模型下的估计，**不是**本项目 MuJoCo 软接触的精确成功阈值：抬升加速度、接触面姿态/数量、指尖几何、动态摩擦和数值软约束都会改变结果。真正是否举起需由模拟轨迹与接触记录验证。[MuJoCo：Contact parameters](https://mujoco.readthedocs.io/en/4.2.0/modeling.html#contact-parameters) · [Computation：Contact](https://mujoco.readthedocs.io/en/4.2.0/computation/#contact)

## 5. 状态机：给每个阶段一个可观察的进入/退出条件

以下是**本项目拟采用的任务设计约定**，不是 MuJoCo 自带的状态机或已经验证的性能：

| 阶段 | 控制意图 | 建议记录/判定条件 | 不能偷换的概念 |
| --- | --- | --- | --- |
| `APPROACH` | 保持打开状态，支架沿 `+x` 水平接近并对准物体 | `approach_x` 目标/实测位置、指尖与桌面/物体的相对位姿 | 视觉上靠近不等于碰到；本模型不是下降接近。 |
| `CLOSE_GRIPPER` | 左右指相向移动并夹持 | 两侧指—物接触、手指位置/速度、目标与力限 | `ncon>0` 可能只来自桌面。 |
| `LIFT_OBJECT` | 在保持夹紧时抬升支架 | 物体底部离桌净空、支架与物体共同上升、双侧接触 | 物体瞬时离桌也可能是碰撞弹飞。 |
| `HOLD_OBJECT` | 停止抬升并持续保持 | 净空连续满足阈值、物体未掉落、在末段保持双侧接触 | 单帧成功不等于稳定抓取。 |

终止标签应**互斥且定义优先顺序**：例如 `SUCCESS` 要求抬升后在保持窗内持续满足净空和合理接触；`OBJECT_DROPPED` 表示进入抬升/保持后物体下降至失败阈值或丢失承托；`GRASP_TIMEOUT` 表示指定步数内未满足阶段条件；`COLLISION_FAILURE` 只用于预先定义的**非预期碰撞**（如手指/支架撞桌），不能把预期的指—物碰撞或最初物体—桌面接触误判为失败。每个阈值的单位、连续时间窗和相互优先级必须写入配置/日志，而不能看结果后随意调整。[MuJoCo：Simulation loop](https://mujoco.readthedocs.io/en/4.2.0/programming/simulation.html#simulation-loop) · [MuJoCo：Contact filtering](https://mujoco.readthedocs.io/en/4.2.0/computation/#collision-detection)

## 6. `reset`、时间对齐和复现：成功十次究竟证明什么

MuJoCo 提供 `mj_resetData` 及相关 reset API，用来重置 `MjData`；如果在 reset 后人为设置合法的物体初始 `qpos`、清空速度/控制，还需要 `mj_forward` 计算该初态的世界位置和接触派生量，然后才可开始记录/步进。**把物体初始位置设好只允许发生在 reset 边界，不可在抬升过程中暗中传送物体。**若模型有非默认初始状态，还应检查与 `model.qpos0`、关节地址、自由关节四元数顺序匹配。[API Functions：`mj_resetData` / `mj_forward`](https://mujoco.readthedocs.io/en/4.2.0/APIreference/APIfunctions.html) · [Simulation：State and control](https://mujoco.readthedocs.io/en/4.2.0/programming/simulation.html#state-and-control)

`mj_step` 先做当前状态的 `mj_forward`，再推进积分。故步进后立刻把新的 `time/qpos` 与缓存的 `contact/xpos` 写入同一行，可能发生 W1 已发现的一步错位。W2 的日志应固定一种约定：例如**每次 `mj_step` 后调用 `mj_forward`，再读取位姿、接触与渲染帧**；若采用步前采样也可，但必须全列一致、测试接触边界。CSV 至少应含 `episode_id`、仿真时间、阶段、左右指/支架位置与控制目标、物体底部净空、指—物和物—桌接触、终止状态。接触反馈控制若要在积分前使用最新派生量，应考虑官方的控制回调或与积分器相容的 `mj_step1`/`mj_step2`，不要拿上一帧 `contact` 假装当前反馈。[Simulation：`mj_step` 展开与分步控制](https://mujoco.readthedocs.io/en/4.2.0/programming/simulation.html#simulation-loop)

固定初态下连续成功 10 次是有用的**确定性回归检查**：可发现偶发代码问题，但若 10 次初态、参数、平台完全一样，它们不是 10 个独立随机样本，不能给出统计可靠的泛化成功率。扰动测试必须**先定义**初始位置/姿态/质量等范围及抽样种子，报告每个条件、实际抽样值、总试次和成功/失败，不能只挑成功视频。若没有使用随机化，就直接标注“确定性多次重放”；若使用种子，应保存种子和生成的具体初态。后续比较控制策略时，还要保证共享同一组初始条件，而不是一组容易、一组困难。[MuJoCo：Reproducibility](https://mujoco.readthedocs.io/en/4.2.0/computation/#reproducibility) · [Simulation：State components](https://mujoco.readthedocs.io/en/4.2.0/programming/simulation.html#state-components)

## 7. “概念 → 实验/证据”映射（实际结果另据正式 suite 核对）

**2026-12-25 源码对照：** [MJCF 模型](../assets/mjcf/pinch_lift_v0.xml)已有 `approach_x`、`lift_z`、`left_close`、`right_close` 四个 slide joint，以及独立 `object_free`；四个 `<position>` 执行器均定义 `ctrlrange` 与 `forcerange`。[任务状态机实现](../src/touch_before_failure/w2_pinch_lift.py)只在 `reset()` 初始化物体位姿，按具名 geom pair 分别统计左/右指—物体与物—桌接触，`mj_step` 后调用 `mj_forward` 再采样，并用盒体旋转矩阵计算当前世界系最低点；当前 `observe()` 也定义了四个关节的 `qvel` 字段。这些是**源码结构核对**；是否通过抓取仍应看后文所列正式 CSV/JSON，不能仅由代码外观推断。`observe()` 中的 `actuator_force` 是步进后新状态再做 `mj_forward` 得到的瞬时执行器输出，不能未经说明就称作上一积分步内实际施加的时间平均力；要研究这一差别应设计独立步前/步后记录。

| 研究概念 | 应有的代码/实验 | 验收证据 | 最可能的误读 |
| --- | --- | --- | --- |
| 运动学树与独立自由物体 | 一个桌面、支架、两个指尖、独立 `freejoint` 物体的 MJCF | 编译成功，具名 body/joint/geom 与预期轴/尺寸一致 | 把物体挂在夹爪树下却称“抓起”。 |
| 受限执行器 | 驱动支架与两指，记录目标、位置、速度、输出力 | 轨迹与执行器限制元数据 | 把目标值当实际力，或把 `ctrlrange` 当输出力限。 |
| 双侧接触 | 分别筛选左右指—物体与物—桌 pair | 每阶段接触时间序列 | 只看 `ncon>0` 就说抓住。 |
| 四阶段状态机 | `APPROACH/CLOSE_GRIPPER/LIFT_OBJECT/HOLD_OBJECT` | 每阶段开始/结束条件、超时/失败原因 | 结果后改阈值提高成功率。 |
| 抬升成功与失败 | 物体底部净空和保持窗；掉落/超时/异常碰撞互斥标签 | 完整 episode CSV/JSON，含失败案例 | 单帧离桌/碰撞弹跳即算成功。 |
| reset 与扰动 | 重置全状态后改变初态，固定条件连跑，再预定义扰动 | 具体初态、次数、逐条件结果；只有随机抽样时才需要种子 | 把同一轨迹复制十遍称独立成功率。 |
| 演示材料 | 从实际仿真状态渲染视频、曲线 | 记录模型/帧时刻/编码信息 | 将仿真画面称真实硬件录像。 |

**正式实测证据索引（2026-12-25）：** [W2 实验报告](../reports/weekly/week_02.md)、[完整 suite JSON](../reports/data/w02/w2_suite.json)和[检查日志](../reports/data/w02/validation_log.txt)记录固定初态 10 次逐行一致且全部达到项目自定义 `SUCCESS`；预声明的 8 个确定性位置扰动为 7 次 `SUCCESS`、1 次 `OBJECT_DROPPED`，其中偏置 `(+0.025,+0.015) m` 的[原始失败 CSV](../reports/data/w02/perturb_diag_plus_25_15mm.csv)予以保留。它们只说明**该模型、该控制器、这些列出的条件**，不是从论文移植的抓取质量分数，也不是未知条件下的统计成功率。

## 8. 查证问题的结果与未解决边界

1. **机构与控制符号：** [空载闭合轨迹](../reports/data/w02/unloaded_closure.csv)显示左右关节同向增加、净开口缩小；这支持当前 `+y/−y` 轴设置。具体终值和试验条件见[技术报告](../reports/weekly/week_02_technical_report.md)。
2. **双侧接触与离桌：** [固定初态 CSV](../reports/data/w02/fixed_01.csv)分别记录左/右指—物及物—桌接触，末行双侧仍为真、桌面为假，物体底部净空满足预定义阈值；这比全场 `ncon>0` 有更清晰的物理含义，但本周**没有逐接触点力/摩擦锥分析**。
3. **因接触举起，而非传送：** [任务代码](../src/touch_before_failure/w2_pinch_lift.py)仅在 `reset()` 边界写自由物体初位姿，局内通过夹爪执行器控制；[实验报告中的故障注入](../reports/weekly/week_02.md)表明禁闭合/禁抬升会失败，反证“物体被隐式绑在夹爪上”的简单解释。
4. **固定条件与扰动：** 10 次固定重放是确定性回归；八个预先列明的 `(x,y)` 中有一例在抬升早期失去双侧接触并落回桌面。不能由这个小而固定的矩阵估算泛化率，更不能把人为故障并入自然扰动分母。
5. **视频与数据：** [suite 元数据](../reports/data/w02/w2_suite.json)记录 46 帧来自固定基线重放并与 CSV 比对；最后视频帧为仿真 `0.902 s`，而 CSV 终止为 `0.906 s`，末端判据应看数据，不应看视频末帧猜测。
6. **尚未解决：** 质量/摩擦和指垫柔性的系统变化、真实接触力坐标系下的精确受力、采样频率敏感性、未知物体/硬件的 sim-to-real 验证均未在 W2 完成；本周也未生成 W3 的滑移真值标签。

## 资料索引（2026-12-25 查阅；以官方文档与原论文为主）

1. MuJoCo 官方，[Modeling：MJCF 运动学树、默认值、接触参数](https://mujoco.readthedocs.io/en/4.2.0/modeling.html)。
2. MuJoCo 官方，[XML Reference：body / joint / geom / actuator](https://mujoco.readthedocs.io/en/4.2.0/XMLreference.html)。
3. MuJoCo 官方，[Programming / Simulation：reset、状态、控制与步进时序](https://mujoco.readthedocs.io/en/4.2.0/programming/simulation.html)。
4. MuJoCo 官方，[Python bindings：`MjModel`、`MjData`、具名访问与渲染](https://mujoco.readthedocs.io/en/4.2.0/python.html)。
5. MuJoCo 官方，[Computation：碰撞/接触、执行器、可复现条件](https://mujoco.readthedocs.io/en/4.2.0/computation/)。
6. MuJoCo 官方，[API Functions：`mj_resetData`、`mj_forward`、`mj_contactForce`](https://mujoco.readthedocs.io/en/4.2.0/APIreference/APIfunctions.html) 与 [API Types：`mjData`、`mjContact`](https://mujoco.readthedocs.io/en/4.2.0/APIreference/APItypes.html)。
7. Jeffrey Mahler 等，[*Dex-Net 2.0: Deep Learning to Plan Robust Grasps with Synthetic Point Clouds and Analytic Grasp Metrics*（RSS 2017，arXiv:1703.09312）](https://arxiv.org/abs/1703.09312)。其真实机器人结果仅作背景，不作为本项目 W2 成绩。
8. Carlo Ferrari 与 John Canny，[*Planning Optimal Grasps*（ICRA 1992，DOI: 10.1109/ROBOT.1992.219918，原论文出版记录）](https://doi.org/10.1109/ROBOT.1992.219918)。本文未计算其广义力空间中的抓取质量指标。
9. Chung Min Kim、Michael Danielczuk、Isabella Huang、Ken Goldberg，[*IPC-GraspSim: Reducing the Sim2Real Gap for Parallel-Jaw Grasping with the Incremental Potential Contact Model*（arXiv:2111.01391，2021 提交、2022 修订的原始预印本）](https://arxiv.org/abs/2111.01391)。其柔性指垫和实物评估不适用于本文刚性指尖教学模型。
