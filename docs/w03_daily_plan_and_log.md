# W3 分日计划与实做日志：接触信号、滑移代理标签与 episode 数据

> **原计划周次：** 2027-01-11（周一）—2027-01-17（周日）。**本记录开始日期：** 2026-12-25（Asia/Shanghai），应用户要求提前执行。下文“第 1—6 天”分别对应原计划 01-11—01-16 的工作包，**不是声称已经在未来六个自然日分别工作**。每项“实做”另写真实操作日期、命令/参数、观测、失败和修复；尚无证据的事项保留待执行，不以计划冒充结果。第 7 天（01-17）项目所有者本人复核尚未发生。

## 记录约定与预先固定的验收边界

每个工作包分别写：①原计划日期和目的；②实际执行日期/时间；③使用的文件、命令、阈值及种子；④成功/失败/报错的原始证据；⑤修改原因与复跑结果；⑥仍未解决的限制。助手完成的工作称为**仓库操作/助手视角学习记录**，不能写成项目所有者已经亲自学习、耗时六天或形成心理感受。

正式实验设计、39 个条件矩阵、主标签阈值与敏感性网格已经写入[W3 预声明](w03_preregistration.md)；理论依据与概念检查在[W3 概念研究](w03_concept_research.md)。这些文件是**设计证据**，不是正式实验结果。W3 只构建仿真接触信号与刚性相对滑动**代理**标签，不提前声称真实触觉、完整滑脱预测、W4 控制对比或 W5 学习模型效果。若正式运行后设计必须变更，保留旧版预声明与失败记录，注明新版本写入时间，不把事后改动伪称事前固定。

## 第 1 天｜原计划 2027-01-11，周一：研究问题与实验预声明

**计划细化：**

1. 对照 W2 的 20 ms 常规采样间隔、接触 flag 与四阶段终止，明确哪些问题不能从 W2 的 CSV 直接回答。
2. 用 MuJoCo 官方资料和原论文区分接触、相对切向运动、局部初始滑移、接触丢失、物体掉落与提前预警；限定本项目“滑移代理”的含义。
3. 在看 W3 正式输出之前固定独立变量、初始条件、种子/抽样法、39 局分母、主事件阈值、敏感性网格和失败保留规则。
4. 定义 pilot 与正式矩阵分开；不能将调试局混入正式 39 局，也不能挑选有利初态或视频。
5. 写出接触力坐标系、单位、物理步后采样、数据字段和标签泄漏边界，作为后续代码测试依据。

**实做记录｜实际 2026-12-25（不是 2027-01-11）：**

1. 对照 [W2 逐局证据](../reports/data/w02/w2_suite.json) 与[W2 实验报告](../reports/weekly/week_02.md)，确认其常规 CSV 名义间隔为 `0.020 s`，接触主要是左右 flag；它适合核对四阶段和最终结局，却不能重建 2 ms 接触力、同点相对切速或短暂断接触。我没有把 W2 的掉落结果直接改名为“滑移真值”。
2. 查阅 MuJoCo 官方接触与 Jacobian 文档及相关原论文，在[概念研究](w03_concept_research.md)记下：`mj_contactForce` 是接触局部坐标系输出，`mj_jac` 可求世界点速度；几何接触、有效支撑、切向运动、初始微滑与最终掉落不可互换。这是**助手的资料与代码理解记录**，不证明项目所有者本人已经读完。
3. **13:54 +08** 写入[预声明](w03_preregistration.md)，单独形成 Git 提交 `14f2759`：`13` 位置 × 指垫滑动摩擦 `1.5/0.6/0.2`＝`39` 个正式 episode；`default_rng(20261225)` 一次生成四组随机初态；主规则每侧法向力 `≥0.05 N`、两侧聚合切速最大值 `≥0.10 m/s` 连续 `10` 个 `0.002 s` 步；敏感性 `0.05/0.10/0.20 m/s × 5/10/20` 步。固定失败也保留、pilot 单列、不在看结果后改阈值。
4. **时间顺序核对：** 后来的[正式套件](../reports/data/w03/w3_suite.json)明确记录 `preregistration_commit=14f2759`，实际开始是 **14:34:27 +08**，晚于预声明。第 1 天工作包只完成**设计**，这里不把 14:34 后观察到的 `12/27` 结局写作预声明时已经知道。

**本组认识/局限：** 最初容易把“掉落”当滑移标签；现在把任务结局、接触失联和连续切速代理分开。预声明不等于物理真值，固定矩阵也不是总体成功率抽样。

## 第 2 天｜原计划 2027-01-12，周二：逐接触点的信号与有效摩擦

**计划细化：**

1. 逐个筛选具名 `left_pad—object_geom`、`right_pad—object_geom`；桌面—物体接触独立记录，不把全局 `ncon>0` 当双侧夹持。
2. 对每个有效接触点记录 `geom1/geom2`、`pos`、`frame`、法向/两个切向、`efc_address`、`contact.friction`，明确世界系与接触局部系。
3. 调用 `mj_contactForce` 得当前局部六维接触力，保存原始值和逐侧聚合，不把 `actuator_force` 改名为指尖法向力。
4. 构造只改物体摩擦与改指垫摩擦的对照，检查 W2 模型 `pad priority=1` 是否导致有效 pair 摩擦未变；若未变，记录配置问题并修正正式条件，绝不报告成“低摩擦已测试”。
5. 对无接触、接触存在但无有效受力、多个接触点和非有限数编写边界测试；保存最小 pilot 命令和数据。

**实做记录｜实际 2026-12-25（不是 2027-01-12）：**

1. 在 W2 MJCF 上先做**临时 API 探针**：本机 MuJoCo `4.2.0` 的 `contact.frame` 可按 `3×3` 读，`mj_contactForce(..., np.zeros(6))` 可用；但仅确认接口，不把临时控制台输出当正式数据。
2. 以[W3 接触模块](../src/touch_before_failure/w3_contact.py)筛选具名左/右指垫—目标物体点，记录世界坐标的接触点和完整 frame、五个有效摩擦分量、局部三维力/三维力矩、`efc_address`；逐侧按正法向有效点聚合，另记物—桌 flag。预正式代码审查发现初稿漏了两个切向 frame 轴、四项摩擦分量和三项力矩，已**补齐字段**，不是运行异常；核对见[点级 CSV](../reports/data/w03_pilot/points/pilot_center_nominal.csv)与[测试](../tests/test_w3_contact.py)。有几何点但 `efc_address<0` 或法向力不足不能算有效支撑。
3. **14:26:02 +08** 运行 5 局独立 pilot，命令：

   ```powershell
   .\.venv\Scripts\python.exe scripts/run_w3_suite.py --mode pilot --output-dir reports/data/w03_pilot
   ```

   [pilot 汇总](../reports/data/w03_pilot/w3_suite.json)及[控制台/验证记录](../reports/data/w03_pilot/validation_log.txt)显示 `5/5 completed`、无运行异常：`pilot_center_nominal` 为 `SUCCESS+1` 代理事件；`pilot_known_offset` 为 `OBJECT_DROPPED+1`；`pilot_center_low_pad_mu` 为 `OBJECT_DROPPED+0`；`pilot_no_close` 为 `GRASP_TIMEOUT+0`；`pilot_object_mu_only` 为 `SUCCESS+1`。这些都是**诊断局，不混入正式 39 局**。禁闭合的[轨迹](../reports/data/w03_pilot/cases/pilot_no_close.csv)无指—物点行，不能填零当稳定。
4. **STAR｜摩擦配置疑点：** S：直觉上只把物体摩擦调小似乎就能制造低摩擦夹持；T：确认**实际 pair** 的摩擦真的降低；A：pilot 读取 `contact.friction[0]`，只改物体到 `0.2` 而指垫 `1.5` 时仍为 `1.5`，改两侧指垫到 `0.2` 才变为 `0.2`；R：正式条件更改**指垫**而非只改物体，正式元数据逐局核对有效值 `1.5/0.6/0.2`。预声明未因 pilot 结局改动；该现象与指垫 `priority=1` 相符。

**本组认识/局限：** 局部接触力不能当执行器力；一个 `ncon>0` 也不证明左右都能支撑。pilot 运行时 W3 代码尚未提交，汇总的 `git_worktree_dirty_at_run=true`，因此不能把 pilot 冒充干净提交的正式复跑。

## 第 3 天｜原计划 2027-01-13，周三：同点相对切向运动

**计划细化：**

1. 对每个指—物接触点的同一世界系位置 `p`，分别求指垫与目标物体 `mj_jac` 位置 Jacobian，乘同一时刻 `qvel` 得点速度。
2. 计算 `v_rel = v_object − v_pad`，再用接触法向投影 `v_t = v_rel − (v_rel·n)n`；保存速度向量、两条局部切向分量和非负范数，单位 m/s。
3. 用静止/共同运动、纯法向接近、已知切向相对运动测试符号、单位和投影；多点接触按预声明的法向力加权平均聚合，不能跨帧按 `contact_index` 硬配对。
4. 在真实 MuJoCo pilot 逐步取样，不靠 W2 每 10 步的稀疏记录补造漏掉的接触变化。

**实做记录｜实际 2026-12-25（不是 2027-01-13）：**

1. 临时接口探针确认 `mujoco.mj_jac(model,data,jacp,None,contact.pos,body_id)` 可运行，当前模型 `jacp` 形状 `3×nv`、`nv=10`；这本身不证明速度计算正确。
2. [正式实现](../src/touch_before_failure/w3_contact.py)在每个物理步执行 `mj_step→mj_forward→读取 contact`，同一世界接触点 `p` 求 `v_object(p)` 和 `v_pad(p)`，相减后用接触法向 `n` 算 `v_t=v_rel−(v_rel·n)n`，逐点写世界速度分量、法向速度、切向速度分量与范数；同侧用正法向力作权重，存聚合切速。`mj_forward` 不推进仿真时间，`contact_index_this_step` 不跨时刻当同一点 ID。
3. 代码审查/测试时，在**真实双侧接触构型**保持 `qpos`，给 identity 姿态自由物体已知世界平移和角速度，逐点比对 `mj_jac@qvel` 与解析式 `v+ω×r`、法向/切向投影；清零全部 `qvel` 后切速约零。此解析测试是在正式数据采集**之后补充的审计测试**，没有影响已冻结的 39 局或主标签；源码见[`test_known_free_body_twist_matches_same_point_jacobian_and_contact_projection`](../tests/test_w3_contact.py)。
4. 有接触时原始逐点记录在[正式点级目录](../reports/data/w03/points/)；无点时 CSV 的速度字段留空，不用 `0 m/s` 编造“稳定”。本组没有观察到 `mj_jac` 的运行异常；若真实触觉设备没有 `qvel`，不能照搬此仿真 oracle。

**本组认识/局限：** 我能解释“同一世界点”避免了用物体质心速度直接代替接触点速度，但接触点每步可能变，刚性接触的相对切速仍不是软指垫局部微滑真值。

## 第 4 天｜原计划 2027-01-14，周四：代理标签、连续窗与敏感性

**计划细化：**

1. 按[预声明](w03_preregistration.md)实现 `NOT_EVALUABLE`、`STABLE_CONTACT_PROXY`、`TRANSIENT` 与 `SLIP_PROXY` 的离线标注；初态行不参与，缺一侧有效接触不能当稳定负例。
2. 区分离线回填的候选段开始时刻与真实在线最早可判定时刻（第 10 个连续合格步）；不得把前者冒充预警提前量。
3. 人工小序列测试恰好 9/10/11 步、断裂重置、力门限、阶段边界、多个事件，以及 episode 结束时不足窗口；人工序列仅测逻辑，不计入物理实验分母。
4. 在正式结果上保留主标签及 9 组**预声明**阈值/窗口敏感性，不事后挑选恰好最能区分成败的一组。

**实做记录｜实际 2026-12-25（不是 2027-01-14）：**

1. 13:54 的[预声明](w03_preregistration.md)先固定主规则和 9 组网格。然后实现在线连续窗：非 LIFT/HOLD、任一侧力不足、速度低于阈值都断开窗口；在线 1—9 步叫 `PENDING_CANDIDATE`，第 10 步才输出 `SLIP_PROXY=1`。完整 episode 离线审计后，未确认短段才叫 `TRANSIENT`；已确认段可回填第一步 onset，但 `causal_confirmation_time_s` 仍是第 10 步。初态 `command_phase=INITIAL`，一律不可评价。
2. **STAR｜语义与采样 bug（代码审查发现，非 traceback）：** S：初版在线前缀叫 `TRANSIENT`，会给尚未结束的段事先下结论；低频函数还把非固定网格的末行插入，可能虚增事件可见性；力门限失效与几何双侧失联也混写。T：保证因果标签与固定观测格点的口径；A：改在线状态为 `PENDING_CANDIDATE`，离线短段才叫 `TRANSIENT`，删除额外末行，拆成 `bilateral_force_validity_loss_event` 与 `bilateral_geometric_contact_loss_event` 并保存全部时刻；R：人工 9/10 步、缺接触、阶段切换和下采样边界测试通过。修复在 pilot 前完成，见[pilot 验证日志](../reports/data/w03_pilot/validation_log.txt)。
3. pilot 的中心成功、偏置掉落均出现主事件；低摩擦掉落没有主事件。这只检查逻辑与反例，不根据 pilot 改阈值。正式数据生成后，九组重标结果写入[敏感性逐事件 CSV](../reports/data/w03/sensitivity_events.csv)和[正式汇总](../reports/data/w03/w3_suite.json)：主 `0.10 m/s × 10 步` 为 `13` 事件/`13` 局、`183` 个候选段中 `170` 个不足窗；最宽松 `0.05×5` 为 `18` 事件/`16` 局，`0.20×10` 与 `0.10×20` 均为 `0`。九组全列在[实验报告](../reports/weekly/week_03.md)，未把结果较好的一组事后替换主规则。

**本组认识/局限：** 我把离线回填 onset 与在线确认分开；`0.468 s` 的中心案例须到 `0.486 s` 才确认。任何只靠第一个候选步声称“提前 18 ms 报警”的说法都是未来信息泄漏。人为阈值敏感，不能将代理事件直接命名为真实滑移。

## 第 5 天｜原计划 2027-01-15，周五：39 局正式矩阵与 episode 数据管线

**计划细化：**

1. 用 `default_rng(20261225)` 按预声明顺序**仅生成一次**四组随机初态，保存原始值与 `10⁻⁶ m` 四舍五入后施加值；三档摩擦共享同一组坐标。
2. 每局 reset 并按 `0.002 s` 物理步记录完整状态、左右逐点/逐侧接触、有效摩擦、代理标签、W2 任务结局和终止原因；异常与失败不得删出 39 局矩阵。
3. 记录源码/MJCF 哈希、依赖版本、Git 提交、seed、实际坐标、控制参数及标签定义版本，形成逐 episode CSV、汇总 JSON、清单和可重放命令。
4. 独立重放代表性成功、失败、带标签和无标签案例；检查相同条件结果一致，但不把重复重放算进正式分母。
5. 明确 W5 使用时按 episode 分组、防止相邻帧跨集合；由当前切速定义的标签不可又以同一切速作为所谓“提前预测”输入。

**实做记录｜实际 2026-12-25（不是 2027-01-15）：**

1. 正式前已完成[实施与 pilot](../src/touch_before_failure/w3_contact.py)，Git 提交 `2b52341`。随后发现一个**运行元数据采集顺序**问题：若输出目录创建后才调用 `git status`，脚本新生成的未跟踪文件会把“运行开始前是否干净”误报为脏。把 `git_dirty()` 移到输出目录创建**之前**，单独提交 `c47ce4f`；这是审查修复，不是实验中断或物理求解错误。
2. 用 `numpy.default_rng(20261225)` 一次生成四个位置，每个先 `uniform(-0.020,0.020)` 得 x，再 `uniform(-0.010,0.010)` 得 y，`np.round(...,6)` 后施加；三个摩擦档共享。实际施加值为 `seeded_01=(0.009666,0.009997)`、`02=(0.013254,0.001975)`、`03=(−0.016080,0.008762)`、`04=(0.012887,−0.004651) m`，原始未舍入值及固定九位置见[正式 JSON 的 `position_samples`](../reports/data/w03/w3_suite.json)。没有每档重新抽样或只保留 seed。
3. **14:34:27—14:34:30 +08**，从提交 `c47ce4fbb88b623fe7019e12229ecac97f0dfbda` 运行正式命令（输出目录此前为空）：

   ```powershell
   .\.venv\Scripts\python.exe scripts/run_w3_suite.py --mode formal --output-dir reports/data/w03
   ```

   [正式控制台日志](../reports/data/w03/formal_console.txt)逐个列出 `01/39` 至 `39/39`；[正式汇总](../reports/data/w03/w3_suite.json)记录 `run_status=complete`、`completed=39/39`、`error_case_count=0`、运行前 `git_worktree_dirty_at_run=false`。平台 Windows 11，Python `3.12.13`、NumPy `2.5.5`、MuJoCo `4.2.0`；MJCF 和源码 SHA-256 在 JSON 的 `source_sha256`，逐文件哈希在[清单](../reports/data/w03/sha256_manifest.json)。无正式运行 traceback，不能虚构报错。
4. 正式结果：`12 SUCCESS`、`27 OBJECT_DROPPED`；`μ=1.5` 的 13 局全有主代理事件（12 成功、1 失败），`μ=0.6/0.2` 的 26 局全掉落但零主事件。总计 `26,796` 个逐步行（含初态）、`26,226` 个逐点行，文件为[39 份逐步 CSV](../reports/data/w03/cases/)、[39 份逐点 CSV](../reports/data/w03/points/)和[逐局 JSON](../reports/data/w03/metadata/)。这不是 39 次随机独立总体成功率测量，故不做泛化概率表述。
5. 用同一局原始数据复核：中心 `μ=1.5` 的事件 onset `0.468 s`、第十步确认 `0.486 s`，但 `0.460 s` 已首次双侧力门限失效；失败偏置 `μ=1.5,(+25,+15) mm` 的首次失效 `0.476 s`、事件 onset `0.480 s`、确认 `0.498 s`、再失联 `0.520 s`、回桌 `0.668 s`、最大净空 `0.034495 m<0.035 m`。由[两条 CSV](../reports/data/w03/cases/)和元数据可追踪；这些不是首次失联前预警。

**本组结束时的复跑边界：** pilot 与正式在同机产生的相同条件行为可对照，但 pilot 工作树为脏、正式为干净且统计分母不同；它们本身不是独立干净检出的逐字节复跑。独立克隆复跑后来确实完成，时间、失败的命令编排与字节比对另记在第 6 天工作包；仍不能据此推断跨机器/跨平台一致。W5 的 episode 分组、防同帧特权速度标签泄漏是后续约束，不是本周模型训练成果。

## 第 6 天｜原计划 2027-01-16，周六：可视化、错误复盘、报告与发布核验

**计划细化：**

1. 从保存的同一 episode 原始 CSV 画法向/切向力、相对切速、阈值与连续窗、有效接触、物体净空及阶段边界；至少检查一条有主标签和一条无主标签/仅短暂候选的真实轨迹，若缺某类则如实注明。
2. 逐条复盘物体掉落但无标签、成功却出现短暂滑动代理、失去接触后不能求切速等边界；区分**接触/标签错误**与**控制/动力学失败**。
3. 在同一条 2 ms 基线轨迹上每 5/10 步抽样，比较 10/20 ms 观察到事件的时刻与漏采；不把低频单帧等同连续 20 ms 滑动。
4. 写 W3 实验、技术、第一人称**助手操作记录稿**三份报告；用 STAR 记录真实报错、定位、修复和复跑，不虚构用户本人经历。若未发生报错，不编造报错故事。
5. 核对报告中的数字与 CSV/JSON、图像、模型/代码哈希；运行 pytest/Ruff、同机独立检出复跑和相对链接/发布文件哈希检查；检查拟公开文件不含个人凭据，再推送 GitHub，核对远端 SHA 和 Issue 状态。

**实做记录｜实际 2026-12-25（不是 2027-01-16）：**

1. 从**正式**逐步 CSV 选三条可复核轨迹绘图：[中心成功且有事件](../reports/figures/w03/event_trace.png)、[中心低摩擦掉落但无事件](../reports/figures/w03/no_confirmed_event_trace.png)、[已知偏置掉落且有事件](../reports/figures/w03/task_failure_trace.png)；另有[39 格条件矩阵](../reports/figures/w03/condition_matrix.png)和[九组敏感性图](../reports/figures/w03/threshold_sensitivity.png)。[绘图清单](../reports/figures/w03/plot_manifest.json)保存所用 `case_id`、CSV 和图名；图只是展示，不取代原始力/速度/阶段记录。
2. 从完整 `2 ms` 步后轨迹每 `5/10` 步固定取样，得名义 `10/20 ms` 观察，不改积分步长、不额外插入终止行。主事件 `13/13` 在两种低频网格中至少有一个点落入事件窗；但主规则的 `170` 个短候选段，在 `10 ms` 下漏 `98` 个、`20 ms` 下漏 `129` 个。中心成功局参考 onset `0.468 s`，低频首次见到分别 `0.470/0.480 s`。数字见[正式 `visibility_summary` 与逐局 `sampling_visibility`](../reports/data/w03/w3_suite.json)。单个 20 ms 点**不能**证明参考轨迹的 10 步连续性。
3. 回看结局反例：`μ=1.5` 的成功局可出现事件，`μ=0.6/0.2` 的失败局可无事件；后者并非切速一直低——中心 `μ=0.6` 有定义的聚合切速峰值约 `1.005 m/s`，但双侧受力断续、主候选段不足 10 步。力门限失效与几何失联分别累计 `171/172` 次，这些是可反复发生的**转换事件**，不等于 171/172 次独立失败。详细时间线在[实验报告](../reports/weekly/week_03.md)。
4. **预声明字段缺口及修复：** 正式逐步 CSV 没有预声明提出的“逐侧中位切速”，不能追改原始 39 局再声称从运行开始就有。**14:46:42 +08** 从保存的逐点 CSV 按 `efc_address≥0 且 f_n>0` 算每步左右中位数，形成[事后派生表](../reports/data/w03/derived_side_speed_median.csv) `26,796` 行／`39` 局，无有效点留空；对原逐步表有效点数/最大切速做逐行核对。[provenance](../reports/data/w03/derived_side_speed_median_provenance.json)记录源/输出/脚本哈希及“非新仿真、未改标签/阈值”。这补齐**描述字段**，不能抹掉原 CSV 的遗漏。
5. 运行与检查记录：pilot 前聚焦检查为 **26 个 pytest 通过**、Ruff `src/scripts/tests` 通过，见[pilot 验证日志](../reports/data/w03_pilot/validation_log.txt)；正式后追加已知刚体 twist 解析测试，再次执行：

   ```powershell
   .\.venv\Scripts\python.exe -m pytest -q
   .\.venv\Scripts\python.exe -m ruff check src scripts tests
   ```

   本机输出为 **27 passed** 与 `All checks passed!`。两项是代码/数据管线检查，不等于实物验证。[实验报告](../reports/weekly/week_03.md)、[技术报告](../reports/weekly/week_03_technical_report.md)、[第一人称助手学习稿](../reports/weekly/week_03_learning_report.md)分别记录结果、实现和认识；学习稿不是项目所有者本人已完成学习的签字。

6. **独立干净克隆复跑（实际仍是 2026-12-25，而非原计划 2027-01-16）：** 首次命令编排把**尚不存在的克隆目录**直接作为工作目录，工具在运行脚本前拒绝；没有生成可比较的仿真数据。该错误是执行命令的工作目录错误，不是 MuJoCo、标签或 39 局中的崩溃；没有保存完整原始 stderr，故此处不杜撰其逐字报错。修正为先在已有目录创建本地克隆 `artifacts/w03_clean_checkout/`，再从该克隆根目录运行其[相同版本正式脚本](../scripts/run_w3_suite.py)：

   ```powershell
   .\.venv\Scripts\python.exe scripts/run_w3_suite.py --mode formal --output-dir artifacts/replay
   ```

   我复核该克隆的 `git rev-parse HEAD` 为 `c47ce4fbb88b623fe7019e12229ecac97f0dfbda`，工作树 `git status --short` 为空；克隆输出 `artifacts/w03_clean_checkout/artifacts/replay/w3_suite.json` 记录 **2026-12-25 14:56:16—14:56:19 +08**、`39/39 completed`、`error_case_count=0`、运行前 dirty flag `false`、`12 SUCCESS/27 OBJECT_DROPPED`、`13` 个主事件。它在本地 `artifacts/` 下、被 Git 忽略，**不是可在 GitHub 点击的公开证据链接**；原始正式发布数据仍是[仓库内正式套件](../reports/data/w03/w3_suite.json)。
7. 对照复跑输出与发布目录，逐路径 SHA-256 比较 **39 份 `cases/*.csv` + 39 份 `points/*.csv` + 1 份 `sensitivity_events.csv`＝79/79 CSV 字节完全一致**；另核对 `position_samples`、三档摩擦、主规则、结局计数、9 组敏感性、10/20 ms 可见性汇总，以及 39 局的事件起止/接触失联时间/结局等核心字段均相等。可复核的对照方式是分别枚举两个目录的相对 `*.csv` 路径，计算 SHA-256 并检查两组键集合与每项哈希一致；只比较被实际验证的**数值 CSV 与结果字段**，不把含运行时间/路径的两个 `w3_suite.json` 说成逐字节一致。
8. **跨检出哈希限制与验证器补救：** 克隆中的 `src/w2_pinch_lift.py`、`src/w3_contact.py`、`scripts/run_w3_suite.py` 等文本在 Windows 被检出为 CRLF，主工作树相应文件是 LF；因此两目录的**源文件原始字节 SHA-256 不相同**。初版验证器从主工作树解析克隆的源码路径时误报源哈希不符；我修成只对**源码**接受 LF/CRLF 等价，正式/复跑原始 CSV/JSON 的 SHA-256 仍坚持逐字节一致。随后 `scripts/validate_w3_evidence.py` 对正式和克隆目录各自通过，均核查 39 局和各自 119 份原始文件。两次 CSV 一致仍是**同一 Windows 主机、同一 Git 提交/依赖环境**的结果，不证明跨平台字节级复现；[模型 MJCF](../assets/mjcf/pinch_lift_v0.xml)因 LF 已固定，两处原始哈希一致。
9. **发布前审计：** 39 局正式数据的原始 119 文件清单和 5 局 pilot 的 17 文件清单，均检查了工作树与 Git 暂存 blob 的字节级 SHA-256；`27 passed`、Ruff、5 张 PNG 解码、7 份暂存 Markdown 的 229 个相对链接和启发式敏感信息检查均通过。启发式扫描不是“绝无任何隐私问题”的数学证明。[正式验证日志](../reports/data/w03/validation_log.txt)记录执行口径。
10. **GitHub 发布 STAR（实际 2026-12-25）：** S：首次 `git push origin main` 到 `github.com:443` 遇连接重置，重试 HTTP/1.1 后仍连接超时，但 `api.github.com` 可用；T：要发布与本地预声明/正式运行完全相同的四个提交 SHA，不能悄悄用不同的提交历史覆盖。A：尝试 Git Data API 时发现它规范化提交时间区，生成的试探提交 SHA 与本地 `14f2759` 不同，**没有更新远端 main**；随后通过仅绑定本机 `127.0.0.1` 的临时 CONNECT 隧道连接可达的 GitHub IP，仍由 Git 校验 `github.com` TLS，重新执行标准 `git push`。R：远端 `main` 从 `9492403` 推进至数据提交 `9540b6161de66b61b0f7465f21a9bb89818059fd`，GitHub API 与 Git 远端均核对同一 SHA，预声明 `14f2759` 等原提交历史得以保留；仓库内[正式清单](../reports/data/w03/sha256_manifest.json)及[实验报告](../reports/weekly/week_03.md)可在远端读取。随后创建并查验 [W03-001 Issue #3](https://github.com/zenggs05/touch-before-failure/issues/3) 为 `OPEN`。本段仅是发布网络故障，不是 39 局仿真错误；最终补记提交推送后仍须再核对最新远端 SHA。

**仍待本人复核：** 项目所有者第 7 天亲自复跑与解释尚未发生，不能写成已完成。正式 `error_case_count=0`；开发阶段的真实问题是上述审查/语义/字段缺口、复跑命令工作目录错误及发布网络故障，不能编造仿真崩溃堆栈。

## 第 7 天｜原计划 2027-01-17，周日：项目所有者本人缓冲与复核（待办）

项目所有者可在实际发生时独立复跑一局，解释接触局部法向与世界系速度、手算一段 10 步标签窗、指出一次失败/误报的证据，并按真实经历改写助手视角学习稿。**2026-12-25 尚不能记录为本人已完成**；技术交付与本人学习验收应分开。
