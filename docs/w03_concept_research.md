# W3 概念研究：从仿真接触到可审核的滑移代理标签

> **资料查证实际日期：2026-12-25（Asia/Shanghai）。** 原计划第三周为 **2027-01-11—2027-01-17**。下文“第 1—6 天”仅用于对应原计划任务分组，不声称已经经历未来六个自然日；第 7 天的项目所有者本人复核不能由助手预写。本文记录官方资料、原论文与拟检验的定义，**不把设计设想写成已经取得的 W3 实验结果**。

## 1. 计划日与概念理解检查

| 工作包与原计划日期 | 2026-12-25 查证的重点 | 必须通过代码/数据回答的问题 |
| --- | --- | --- |
| 第 1 天 · 2027-01-11 | “接触”“黏着”“相对滑动”“掉落”“提前预警”的区别；软指垫局部初始滑移原论文 | 当前刚性指尖模型究竟能观察哪一种滑动？哪些术语不能借用？ |
| 第 2 天 · 2027-01-12 | `mjContact.pos/frame/geom/dist/friction` 与 `mj_contactForce` | 法向、两个切向在哪里？每个力对应哪一对 geom、哪个仿真时刻？ |
| 第 3 天 · 2027-01-13 | 用 `mj_jac` 求同一接触点处两物体速度，并投影到切平面 | 相对切向速度怎样排除法向分离、整体平移和关节运动？ |
| 第 4 天 · 2027-01-14 | 物理步采样、连续时间窗、阈值及慢蠕变敏感性 | 为什么非零微小速度不能自动标为滑移？接触消失时为何不能直接记为“稳定负例”？ |
| 第 5 天 · 2027-01-15 | episode 元数据、预声明参数/种子、按 episode 分组、标签泄漏 | 同一局相邻帧是否被拆到训练和测试？把定义标签的“真值”输入模型是否构成循环论证？ |
| 第 6 天 · 2027-01-16 | 叠加图、正负例逐条复核、源文件/参数/标签版本追溯 | 图、逐步 CSV、episode JSON 和标签事件是否能定位到同一仿真时间？失败样本有无保留？ |
| 第 7 天 · 2027-01-17 | 项目所有者本人复跑与解释 | 实际发生后再由本人记录：能否不看报告解释坐标系、阈值、一次正例和一次误报？ |

此路线是**学习与验收问题清单**，不是自动证明已经掌握。第三周在[八周计划](plan.md)中的明确交付是“接触信号提取、滑移标签、episode 数据管线”，证据为坐标系说明、可追溯种子、可视化和标签检查；W4 的规则控制对照与 W5 的模型测试不能提前冒充 W3 成果。

## 2. 先厘清研究对象：刚性相对滑动不等于真实触觉“初始滑移”

W2 的盒状刚性指尖可在 MuJoCo 中产生指—物接触、相对运动和接触力，但没有橡胶指垫内部形变场、相机像素、触觉阵列或实物噪声。Dong 等人在 *Maintaining Grasps within Slipping Bound by Monitoring Incipient Slip* 中利用 GelSlim 柔性指垫图像观察接触区域内的局部滑动，并在完全滑脱前调整抓取；那种**接触斑内局部初始滑移**不能直接由本项目的一个刚体接触点速度替代。[Dong 等，原论文 arXiv:1810.13381](https://arxiv.org/abs/1810.13381)

因此 W3 若用两物体接触点的相对切向速度/位移定义事件，应明确命名为**仿真刚性接触的相对滑动代理标签**，不是实物 tactile ground truth，也不自动意味着“即将掉落”。可能存在“接触中缓慢相对运动但未掉落”“短暂接触丢失但后续恢复”“物体落回桌面却无提前滑动窗口”等不同事件。W3 应分别保留连续接触、滑动代理和 W2 的任务结局，避免把 `OBJECT_DROPPED` 直接改名为“滑移真值”。

## 3. MuJoCo 接触几何、坐标系和接触力

`mjData.contact` 中的每一项描述一对 geom 的接触，`geom1/geom2` 是几何体 ID，`pos` 是两个几何体最近点之间的世界系中点，`dist` 是带符号距离。`frame` 在 Python 中可视为 9 个数并重塑为 `3×3`；其第一行是**世界坐标表示的接触法向**，方向从 `geom1` 指向 `geom2`，后两行是切平面基向量。接触编号只在当前状态中有效；下一个时间步接触点数量、排序和位置可能改变，不能把相同数组下标当作同一个可追踪的物理斑点。[MuJoCo 4.2 API Types：`mjContact`](https://mujoco.readthedocs.io/en/4.2.0/APIreference/APItypes.html)

`mj_contactForce(model, data, contact_index, result6)` 返回当前接触**局部坐标系**中的 6 维力/力矩。对常见三维摩擦接触，前三项按法向、第一切向、第二切向解释；应同时记录接触维度、原始分量、法向大小与切向合量，不能把不同接触的有符号切向分量不经旋转直接相加当成世界净力。若需要世界系力，应按 `frame` 基向量变换并说明所讨论的是作用在哪个 geom/body 上；本阶段优先记录逐接触/逐侧**大小**，不预先声称受力平衡。[MuJoCo 4.2 API Functions：`mj_contactForce`](https://mujoco.readthedocs.io/en/4.2.0/APIreference/APIfunctions.html) · [Computation：接触求解](https://mujoco.readthedocs.io/en/4.2.0/computation/)

在 W2 起始状态，物体碰桌也会使 `ncon>0`。W3 必须按具名 `left_pad—object_geom` 与 `right_pad—object_geom` 分开筛选，另记 `table—object_geom`；接触计数、法向力与滑移代理都不能混入桌面接触。`actuator_force` 是关节执行器输出，不是指垫接触法向力；`mj_contactForce` 则是求解器内部的**仿真接触量**，仍非真实触觉测量。[MuJoCo 4.2 API Types：`mjData` 与 `mjContact`](https://mujoco.readthedocs.io/en/4.2.0/APIreference/APItypes.html) · [API Functions](https://mujoco.readthedocs.io/en/4.2.0/APIreference/APIfunctions.html)

### 摩擦参数的易错处：`priority` 与实际 pair 值

MuJoCo 可用 geom 的 `priority`、`fricmix` 等规则组合动态接触参数；优先级不同的两个 geom 发生接触时，较高优先级的一侧会主导相关接触参数。W2 模型的左右 `pad` 设有 `priority="1"`，物体没有同级优先级，因此**仅修改 `object_geom` 上的摩擦系数，不足以证明 pad—object 接触的实际滑动摩擦已变化**。W3 若构造摩擦条件，必须同时记录 `model.geom_friction`、`model.geom_priority` 和每次实际出现的 `mjContact.friction`，并用测试证明确实改变了目标接触 pair；不能凭 XML 中一个数字推断有效参数。[MuJoCo 4.2 Modeling：Contact parameters](https://mujoco.readthedocs.io/en/4.2.0/modeling.html#contact-parameters) · [W2 MJCF](../assets/mjcf/pinch_lift_v0.xml)

## 4. 接触点相对切向速度：建议的可证伪计算

对当前 contact 的世界系位置 `p`，从 `model.geom_bodyid[geom1/geom2]` 找到所属两个 body；分别调用 `mj_jac` 在**同一个 `p`** 求位置 Jacobian `Jp_1/Jp_2`，乘当前 `qvel` 得两侧接触点的世界系速度 `v_1/v_2`。令 `n` 为 `frame` 的第一行，则

```text
v_rel = v_object_at_p - v_pad_at_p               # m/s，世界系
v_t   = v_rel - dot(v_rel, n) * n               # m/s，切平面投影
speed_t = norm(v_t)                             # m/s，非负
```

这样共同随夹爪移动的平移分量会在相对速度中抵消；投影后法向靠近/分离不会被误写成切向滑动。若要保留方向，分别将 `v_t` 投影到 `frame` 的两个切向基，而不是只存 `speed_t`。`mj_jac` 的 `jacp` 为 `3×nv` 的点位置 Jacobian，调用时需核对 body ID、点的世界坐标和 `qvel` 属于**同一个前向计算状态**；基础单元测试应采用已知相对运动的场景验证单位、符号及零运动边界。[MuJoCo 4.2 API Functions：`mj_jac`](https://mujoco.readthedocs.io/en/4.2.0/APIreference/APIfunctions.html) · [Simulation：State and control](https://mujoco.readthedocs.io/en/4.2.0/programming/simulation.html)

该量是**瞬时表面速度代理**，不是追踪同一个软材料点的真实位移；当前步的 `contact.pos` 也不保证是上一帧的同一个几何点。需要位移窗时，应明确它是对代理速度在窗口内的数值积分，而不是声称直接测得指垫变形。若同一步有多个左/右接触点，应保留逐点数值，并定义可审计的逐侧聚合（例如点数、最大/均值切向速度、法向力和），不可挑最有利的点来展示。跨帧不要靠 contact 数组下标匹配点。

## 5. 采样、阈值、标签与慢滑问题

W2 的 MJCF 步长为 `0.002 s`，但公开轨迹常规只每 10 步采样一次（约 `0.020 s`），另加阶段转换/终止行。W3 若要检查接触开始、持续滑动和失去接触的先后关系，应以**每个物理步**采样或先证明稀疏采样不会漏掉关键事件；统一采用 `mj_step → mj_forward → 观测` 的步后时序，记录 `time_s`、`step_index` 和阶段，并让标签窗口使用明确的仿真时长而非含糊的“若干帧”。[MuJoCo 4.2 Simulation：Simulation loop](https://mujoco.readthedocs.io/en/4.2.0/programming/simulation.html#simulation-loop) · [W2 技术报告：采样时序](../reports/weekly/week_02_technical_report.md)

MuJoCo 的接触/摩擦是软约束近似；官方文档明确讨论 sticking friction 中的**slow slippage**。因此若将任何 `speed_t>0` 都叫滑移，数值微动可能成为大量误报。W3 应在查看预实验轨迹并**冻结正式测试前**写定速度阈值、最短连续时间/累计位移及可能的滞回，再报告阈值敏感性；阈值不能看到最终成功率后随意调整。[MuJoCo 4.2 Modeling：Slow slippage](https://mujoco.readthedocs.io/en/4.2.0/modeling.html) · [Computation：NoSlip 与接触](https://mujoco.readthedocs.io/en/4.2.0/computation/)

建议把标签状态至少区分为：① `NO_CONTACT`（不能当作稳定负例）；② 接触持续且未满足阈值的 `CONTACT_NO_SLIP_PROXY`；③ 接触持续且满足事先阈值/窗口的 `SLIP_PROXY`；④ `CONTACT_LOST`（单独事件，后续可能掉落）。如果最终任务是“在掉落前预警”，还须另定义预测目标与严格正的提前量，例如在当前时刻之后的某个固定窗口是否发生接触丢失/任务失败；不能把当前 `speed_t` 当输入，同时把由同一 `speed_t` 立即计算的标签称作有预测价值的模型成绩。此为本项目**拟采用的操作定义**，不是 MuJoCo 自动输出的“滑移真值”。

## 6. Episode 数据管线、种子与防泄漏

每一局应存 `episode_id`、模型/代码版本和哈希、MuJoCo/Python 版本、控制器参数、物体初始姿态/质量、两侧有效接触摩擦、随机种子（若用了随机采样）与实际抽样值、采样步长、标签定义版本、终止理由及文件路径。**固定条件重放**应标为确定性回归，不能复制同一轨迹十次当成十个独立统计样本；若新生成不同初态，先固定随机数生成器种子和抽样范围，再保存每一局真正抽到的参数。[MuJoCo 4.2 Computation：Reproducibility](https://mujoco.readthedocs.io/en/4.2.0/computation/#reproducibility)

未来 W5 若用同一 episode 的相邻物理步同时进入训练与测试，模型可能只记住几乎相同的时间序列。应以 `episode_id` 为 group 做互斥划分，并检查同一原始 episode 或其派生窗口不会跨 split；如需按物体/摩擦条件测试未见域，W7 还应在更高层按条件分组。scikit-learn 官方将同组样本视为相关，推荐 group-aware 的验证拆分。[scikit-learn：Cross-validation iterators for grouped data](https://scikit-learn.org/stable/modules/cross_validation.html#cross-validation-iterators-for-grouped-data)

**标签泄漏还不止于拆分。** 若 `SLIP_PROXY` 由当前世界系相对切向速度阈值定义，而“特征”也直接含当前 `speed_t` 或其未来窗口的函数，那么分类器高分可能只是重算标签，不是从可用接触信号预警。应在数据 schema 中标明 `oracle_for_label_only` 与 `candidate_online_feature`：前者可用于生成/审计标签，后者只包含预测时实际可用且未窥视未来的信息；归一化和阈值调参只用训练/验证集，最终测试集在评估前冻结。Kaufman 等对数据泄漏的经典原论文强调目标相关信息必须在预测时合法可得。[Kaufman 等，*Leakage in Data Mining*，ACM TKDD 2012，DOI:10.1145/2382577.2382579](https://doi.org/10.1145/2382577.2382579) · [scikit-learn：grouped data](https://scikit-learn.org/stable/modules/cross_validation.html#cross-validation-iterators-for-grouped-data)

## 7. W3 应保留的证据与尚未解决的问题

1. **逐步原始记录：** 至少一条接触稳定、一条有滑动代理或失去接触的 episode；逐侧 contact、force、`speed_t`、任务阶段、物体最低点净空和标签状态应能以共同 `time_s` 对齐。若自然条件不能产生所需正例，应如实报告并设计明确标注的诊断性受控实验，不能后填标签。
2. **判据检查：** 测试已知静止/共同运动时的相对速度近零、法向运动不算切向滑动、接触消失不是稳定负例、左/右 pair 不混淆、连续时间窗与单位正确、标签对阈值变化的敏感性。
3. **参数核查：** 记录实际 `mjContact.friction`，验证所声称的“低摩擦”条件确实改变 pad—object 有效接触参数；否则该实验应判为配置错误并修复，而不是报告“低摩擦也全部成功”。
4. **复现与发布：** 检查相同种子与实际抽样参数能重放同一局；保存小规模 CSV/JSON、图和 manifest。原始大型数据与视频如超出仓库合理大小，应明确存储位置及摘要，而非悄悄省略失败例。
5. **开放边界：** 当前代理并非真实柔性指垫触觉；接触力是求解器输出；滑移阈值、连续时间窗、采样频率与模型软约束会影响标签。W3 即使完成，也不能提前宣称 W5 学习模型或 W6 自适应控制的效果。

## 资料索引（2026-12-25 查阅；官方资料与原论文）

1. MuJoCo 4.2 官方，[API Types：`mjContact`、`mjData`](https://mujoco.readthedocs.io/en/4.2.0/APIreference/APItypes.html)。
2. MuJoCo 4.2 官方，[API Functions：`mj_contactForce`、`mj_jac`、`mj_forward`](https://mujoco.readthedocs.io/en/4.2.0/APIreference/APIfunctions.html)。
3. MuJoCo 4.2 官方，[Modeling：contact parameters、slow slippage](https://mujoco.readthedocs.io/en/4.2.0/modeling.html)。
4. MuJoCo 4.2 官方，[Computation：接触、NoSlip、可复现性](https://mujoco.readthedocs.io/en/4.2.0/computation/)。
5. MuJoCo 4.2 官方，[Simulation：state/control 与 step/forward 时序](https://mujoco.readthedocs.io/en/4.2.0/programming/simulation.html)。
6. S. Dong 等，[*Maintaining Grasps within Slipping Bound by Monitoring Incipient Slip*，arXiv:1810.13381](https://arxiv.org/abs/1810.13381)。本文柔性 GelSlim 的局部滑动不是本项目的刚性接触真值。
7. S. Kaufman 等，[*Leakage in Data Mining: Formulation, Detection, and Avoidance*，ACM TKDD 2012，DOI:10.1145/2382577.2382579](https://doi.org/10.1145/2382577.2382579)。
8. scikit-learn 官方，[Cross-validation iterators for grouped data](https://scikit-learn.org/stable/modules/cross_validation.html#cross-validation-iterators-for-grouped-data)。
