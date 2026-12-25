# Week 3 技术报告：逐接触点信号、滑移代理标签与 episode 数据管线

> **原计划周次：** 2027-01-11—2027-01-17。**实际技术执行：** 2026-12-25（Asia/Shanghai），依用户要求提前完成对应工作包；“第 1—6 天”是[原计划任务分组](../../docs/w03_daily_plan_and_log.md)，不是六个已过去的自然日。**正式套件运行：** 2026-12-25 14:34:27—14:34:30 +08。第 7 天项目所有者本人复核仍待本人完成。
>
> **对象与边界：** 本报告的“滑移”仅指 MuJoCo 刚体指垫—物体接触点的**相对切向速度代理** `SLIP_PROXY`。没有柔性触觉阵列、材料接触斑内的局部初始滑移真值、实物测试、学习模型或掉落前预测性能。正式规则在结果产生前写入[预声明](../../docs/w03_preregistration.md)，预声明提交为 `14f2759`；正式数据生成时 Git 提交为 `c47ce4f`，运行前工作树干净。全部数值以下述[正式汇总 JSON](../data/w03/w3_suite.json)和逐局 CSV 为准。

## 1. 从 W2 到 W3：为什么必须换观测层

W2 的 `PinchLift-v0` 已能以真实动力学接触夹起或丢失一个自由盒体，但其常规公开轨迹约每 `0.020 s` 才取一帧，接触字段主要是左右有无几何接触，`actuator_force` 是关节执行器输出，并非指垫法向接触力。由这些数据不能推断接触点的法/切向力、同一点两物体是否相对切向运动，更不能把 W2 的 `OBJECT_DROPPED` 直接当作滑移真值。W3 保留 W2 的[模型](../../assets/mjcf/pinch_lift_v0.xml)、[四阶段控制器](../../src/touch_before_failure/w2_pinch_lift.py)与任务结局，在其**每个物理步**增加接触点提取、逐侧聚合、标签与数据审计。[W2 技术报告](week_02_technical_report.md)说明了原状态机和失败语义。

正式设计固定为 **13 个初始位置 × 两侧指垫滑动摩擦 `μ_pad ∈ {1.5, 0.6, 0.2}` = 39 局**，每个条件仅运行一次。十三个位置由九个列明位置和四个 seeded 位置组成；四个位置用 `numpy.random.default_rng(20261225)` 按 `x` 后 `y` 顺序各抽一次、四舍五入到 `10⁻⁶ m`，三个摩擦档共享同一组施加坐标。原始抽样数和实际施加数均保存在汇总 JSON；固定矩阵不是 39 个从未知总体独立抽得的样本，不能据此估计实物成功率或置信区间。[预声明的矩阵与抽样法](../../docs/w03_preregistration.md)在 pilot/正式结果之前固定。

## 2. 物理步时序、接触筛选和局部力

本实现沿 W2 的 `reset → 控制器给四关节目标 → mj_step → mj_forward → 观测/状态机判断`。`mj_step` 把仿真时间推进 `0.002 s`，步后的额外 `mj_forward` 只更新当前状态所依赖的派生量，不再积分。CSV 的第 0 行为 `time_s=0` 的 reset 状态，`command_phase=INITIAL`，不能参与滑移判定；以后每一行对应一个物理步。`command_phase` 表示**刚驱动该步**的状态，`phase` 表示该步结束、状态机判定后的状态，所以阶段转换行二者可能不同。这个区别决定事件窗是否属于 `LIFT_OBJECT/HOLD_OBJECT`，不能在图上任意互换。[代码：逐步采样](../../src/touch_before_failure/w3_contact.py) · [MuJoCo 官方 simulation loop](https://mujoco.readthedocs.io/en/4.2.0/programming/simulation.html#simulation-loop)

逐点提取只接受具名 `left_pad—object_geom` 或 `right_pad—object_geom` geom pair，按当前 contact 的 `geom_0/geom_1`、`side` 和 `contact_index_this_step` 保存。物体—桌面接触不混入两侧指垫统计；`contact_index_this_step` 只在**当前帧**有意义，不能靠相同索引跨帧追踪一个材料点。`efc_address<0` 的几何候选不算有效求解器受力；逐侧有效点还须有 `force_normal_local_n>0`。保存接触位置 `contact_{x,y,z}_world_m`、接触法向与两条切向世界系基向量、五个实际 `contact.friction` 分量、局部六维接触力/力矩、`contact_dist_m` 和 `efc_address`。这样既能复查模型参数，也不把单一 contact flag 冒充接触力。[MuJoCo 官方 `mjContact`](https://mujoco.readthedocs.io/en/4.2.0/APIreference/APItypes.html) · [`mj_contactForce`](https://mujoco.readthedocs.io/en/4.2.0/APIreference/APIfunctions.html)

令 contact frame 三行依次为世界系表示的 `n,t₁,t₂`，`mj_contactForce` 的前三项 `f_n,f_t1,f_t2` 留在**该接触局部系**。逐点保存 `f_n` 和 `sqrt(f_t1²+f_t2²)`，单位 N；后 3 项局部力矩单位 N·m。这里没有把左右接触的有符号局部切力直接相加成“世界净力”，因为两个局部基与力作用对象需分别变换/定向。执行器 `actuator_force` 仍单列，不充作 `f_n`。同侧多个有效接触点的法向力和为 `F_side=Σ f_n,i`；切向力字段为各点切力**范数之和**，不是世界切力合矢量。[接触坐标和提取实现](../../src/touch_before_failure/w3_contact.py)

### 有效摩擦的配置陷阱

W2 XML 的两侧指垫 `priority=1`，物体 geom 的优先级较低。MuJoCo 的 pair 接触参数由接触双方规则组合，所以**只改物体滑动摩擦不能假定指—物有效摩擦随之改变**。独立 pilot 里，指垫保持 `1.5`、物体改 `0.2` 时实际 `contact.friction[0]` 仍为 `1.5`；指垫改 `0.2` 才看到有效值 `0.2`。因此正式脚本对**两侧指垫**设档，每局从实际 pad—object contact 读取有效滑动摩擦并与设定值核对；39 局的 `effective_friction_check` 均为 `passed`，各档观察值分别为 `[1.5]`、`[0.6]`、`[0.2]`。pilot 是[单独的五局诊断](../data/w03_pilot/w3_suite.json)，**未计入 39 局**。[MuJoCo 官方 contact parameters](https://mujoco.readthedocs.io/en/4.2.0/modeling.html#contact-parameters) · [pilot 检查日志](../data/w03_pilot/validation_log.txt)

## 3. 同一世界接触点的相对切向速度

对一个 pad—object 接触，以 `contact.pos` 的**同一个世界系位置** `p` 分别求两个 body 的位置 Jacobian `J_pad(p)`、`J_object(p)`，乘同一状态的 `qvel`，得到两表面的瞬时点速度。然后计算：

```text
v_pad(p)    = J_pad(p) · qvel                  [m/s，世界系]
v_object(p) = J_object(p) · qvel               [m/s，世界系]
v_rel       = v_object(p) − v_pad(p)           [m/s，世界系]
v_t         = v_rel − (v_rel · n)n             [m/s，接触切平面的世界系向量]
s_i         = ||v_t||                          [m/s，非负]
```

相同整体平移在差分中抵消，法向靠近/分离经投影剔除。代码保存完整 `v_rel`、法向有符号速度、完整 `v_t` 和 `s_i`，让方向、单位与范数可分别复核；法向反号不改变切速范数。它是**刚性接触点瞬时运动学代理**，`contact.pos` 会随帧变化，不等于连续追踪橡胶指腹某一材料点的位移，更不是视觉触觉论文中的局部初始滑移真值。[`mj_jac` 官方说明](https://mujoco.readthedocs.io/en/4.2.0/APIreference/APIfunctions.html) · [Dong 等 2018-10-31 提交的 GelSlim 原论文](https://arxiv.org/abs/1810.13381) · [实现](../../src/touch_before_failure/w3_contact.py) · [概念研究](../../docs/w03_concept_research.md)

多点时逐侧采用**正法向力加权平均** `s_side=Σ(f_n,i s_i)/Σ f_n,i`，正式逐步表同时保存有效点数、`F_side`、最大切速与逐点原值。主标签取 `s_max=max(s_left,s_right)`，不是挑选单个速度最大的接触点；只有左右均有 `F_side≥0.05 N` 才能评估。无接触时速度字段为 null，绝不填零制造“稳定负例”。**实施缺口：** 预声明还要求逐侧中位切速，但首次正式逐步 CSV 没有该列；不能假装它原本就存在。运行后才由未改写的逐点原始 CSV，筛选 `efc_address≥0 且 f_n>0` 的同侧同一步接触点，对其 `s_i` 求普通中位数，形成独立的[26,796 行派生表](../data/w03/derived_side_speed_median.csv)。无有效点留空；派生列仅用于描述/审计，**没有**进入原有标签、事件、阈值或 39 局仿真结果。[派生脚本](../../scripts/derive_w3_median_speed.py)与[来源哈希证明](../data/w03/derived_side_speed_median_provenance.json)明确记录这一补救。[单元/集成测试](../../tests/test_w3_contact.py)还以给定自由刚体线/角速度核对 `Jqvel` 与解析式 `v_center+ω×(p−center)`，并检查 frame 正交、切向速度与法向正交、力/摩擦为有限值。

## 4. 主标签状态机：离线事件不等于在线预警

预声明主规则只在 `command_phase∈{LIFT_OBJECT,HOLD_OBJECT}` 且双侧 `F_side≥0.05 N` 的帧上评估。若 `s_max≥0.10 m/s` 连续 **10 个 `0.002 s` 物理步**，才形成一次 `SLIP_PROXY` 候选段；速度跌破阈值、任一侧力不足、接触中断或阶段退出都会重置连续计数。这里“10 步/20 ms”是按十个离散观测步规定的事件窗口；从首个样本到第十个样本的时间戳差为 `18 ms`，不应把它误称为另有 `20 ms` 的实测提前量。[预声明主规则](../../docs/w03_preregistration.md) · [标签实现](../../src/touch_before_failure/w3_contact.py)

| 字段/状态 | 语义 | 二值字段 |
| --- | --- | --- |
| `NOT_EVALUABLE` | 阶段不在抬升/保持，或双侧力门限未满足；包括无接触 | `null` |
| `STABLE_CONTACT_PROXY` | 合格接触帧但切速低于主门限 | `0` |
| 在线 `PENDING_CANDIDATE` | 当前已高速但连续步数不足 10，结局尚未知 | 在线 `null` |
| 离线 `TRANSIENT` | 一段已结束且仅 1—9 步的高速候选 | 离线 `null` |
| `SLIP_PROXY` | 某连续段最终达到至少 10 步；离线将整段回填 | 离线 `1`；在线从第 10 步才为 `1` |

因此要分开读 `online_label_state/online_confirmed_binary` 与 `label_state/slip_proxy_binary`。离线事件 `onset_time_s` 是**事后知道整段满足窗口后**回填的第一步；`causal_confirmation_time_s` 才是此规则在不窥视未来时最早可以确认的第十步。`bilateral_force_validity_loss_event` 与 `bilateral_geometric_contact_loss_event` 又是两种不同的接触丢失记录，不与 `SLIP_PROXY`、`OBJECT_DROPPED` 合并。[逐点/逐步数据](../data/w03/)可直接审核这些列。

## 5. 正式矩阵的技术观察与反例

正式运行在 Windows 11、Python 3.12.13、NumPy 2.5.5、MuJoCo 4.2.0 下完成：**39/39 局 `completed`，0 个执行异常**，12 个 `SUCCESS`、27 个 `OBJECT_DROPPED`；共保存 26,796 条逐步行（含各局初态行）、26,226 条 pad—object 逐点行。原始数据没有因任务失败或代理事件缺失而删局。下表是这张**固定条件矩阵**的描述，不是统计泛化成绩。[正式 JSON](../data/w03/w3_suite.json) · [条件矩阵图](../figures/w03/condition_matrix.png)

| 两侧指垫滑动摩擦 | episode 数 | `SUCCESS` | `OBJECT_DROPPED` | 有主标签的局 | 主标签事件数 | 实测有效接触滑动摩擦 |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `1.5` | 13 | 12 | 1 | 13 | 13 | `1.5` |
| `0.6` | 13 | 0 | 13 | 0 | 0 | `0.6` |
| `0.2` | 13 | 0 | 13 | 0 | 0 | `0.2` |

这组结果直接反驳“只要最终掉落，前面就一定有本规则滑移事件”：低摩擦 26 局全失败却**无**主标签；高摩擦 12 局成功却有主标签。主事件总数为 13，均在 `LIFT_OBJECT` 开始；它主要捕捉一段**仍有双侧有效受力时**持续的相对运动，而非任务结果的二分类映射。低摩擦中心例即使在可评估瞬间观察到较大的切速（逐局最大约 `1.005 m/s`），双侧有效接触很快断续，最多只留下短候选，无法凑满连续十步；不能因此将无主标签解释成“没有任何相对滑动”。[低摩擦中心轨迹](../data/w03/cases/mu_0p6__center.csv) · [对应图](../figures/w03/no_confirmed_event_trace.png)

三个可复查的时间线：

1. **`mu_1p5__center`，任务成功但有主事件。** 抬升命令从 `0.456 s` 开始，`0.460 s` 首次丢失双侧力有效性；其后主代理段离线 onset 为 `0.468 s`，第十步最早确认 `0.486 s`，最终在 `0.906 s` 任务成功。该代理**晚于**首次力有效性丢失，不能称为在第一次接触风险之前预警。[CSV](../data/w03/cases/mu_1p5__center.csv) · [episode 元数据](../data/w03/metadata/mu_1p5__center.json) · [叠加图](../figures/w03/event_trace.png)
2. **`mu_1p5__diag_plus_25_15mm`，有主事件但任务失败。** 首次双侧力失效 `0.476 s`；离线 onset `0.480 s`、因果确认 `0.498 s`；物—桌再接触 `0.668 s`；到 `1.568 s` 因未随夹爪升至要求高度而判 `OBJECT_DROPPED`。这支持“代理与后续失败可同时出现”，但不支持“它在首次接触失效前预测了失败”。[元数据](../data/w03/metadata/mu_1p5__diag_plus_25_15mm.json) · [失败图](../figures/w03/task_failure_trace.png)
3. **`mu_0p6__center`，任务失败却无主事件。** 首次双侧力失效 `0.460 s`，其后接触多次断续；`0.590 s` 记录离桌后的桌面再接触，`1.556 s` 因未达到抬升条件而终止。该局有 7 个主速度门限候选段，但无一达到 10 连续步。[元数据](../data/w03/metadata/mu_0p6__center.json) · [失败无标签图](../figures/w03/no_confirmed_event_trace.png)

`OBJECT_DROPPED` 是 W2 状态机的失败类别：它可由抬升阶段超时且物体未达到净空条件触发，不必然表示已经完成稳态保持后才“从空中落下”。不区分终止原因就把 27 个失败都叙述为“滑脱”会误读任务。[W2 判据](week_02_technical_report.md) · [正式每局 `terminal_reason`](../data/w03/w3_suite.json)

## 6. 阈值敏感性与低频可见性：不能事后择优

除了主规则，预声明了速度 `{0.05,0.10,0.20} m/s` × 连续窗口 `{5,10,20}` 步的九组网格。以下全是**同一批 39 局轨迹**的重标注，非重新模拟或额外试验；单元格给事件数，不能选最有利一格替换预声明主标签。[敏感性原表](../data/w03/sensitivity_events.csv) · [敏感性图](../figures/w03/threshold_sensitivity.png)

| 速度门限（m/s） | 5 步 | 10 步 | 20 步 |
| ---: | ---: | ---: | ---: |
| `0.05` | 18 | 13 | 2 |
| **`0.10`** | 16 | **13（主规则）** | 0 |
| `0.20` | 16 | 0 | 0 |

对 2 ms 原轨迹固定从 `step_index=0` 起每 5/10 步抽一帧，得到名义 10/20 ms 观察序列；不更改积分步长、控制器或完整分辨率下的事件定义，也不在非网格的 episode 末尾偷偷追加一帧。两种网格都至少有一个采样点落入 13/13 个**已由完整轨迹确认**的主事件段，首次可见相对离线 onset 的延迟分别为 `0—4 ms` 与 `0—12 ms`。但 170 个不足 10 步的短候选段，在 10 ms 网格漏采 98 个、20 ms 网格漏采 129 个；**“至少看见一帧”只证明该时刻被采到，不证明低频数据本身支持连续 10 个 2 ms 步的判定**。[采样可见性算法](../../src/touch_before_failure/w3_contact.py) · [逐局统计](../data/w03/w3_suite.json)

## 7. 数据 schema、审计链与复现边界

每个 `case_id` 分别有一份 `cases/<case_id>.csv` 逐步表、一份 `points/<case_id>.csv` 逐接触点长表、一份 `metadata/<case_id>.json`；本次 39 局均实际观察到 pad—object 接触，因此三类文件都存在。长表用 `(episode_id, step_index, contact_index_this_step)` 定位当前帧接触点；跨帧不能借 `contact_index_this_step` 当恒定接触点 ID。逐步表保留关节位置/速度/控制目标/执行器力、物体位置与最低点净空、左右接触数/有效点数、法切向力、切速聚合、实际摩擦、阶段、在线/离线标签、接触失效和桌面再接触 flag。元数据保留实际初态、控制参数、结局/终止原因、事件起止和确认时刻、敏感性/采样结果、源码/MJCF/编译模型哈希与输出路径。[单局 CSV 示例](../data/w03/cases/mu_1p5__center.csv) · [逐点 CSV 示例](../data/w03/points/mu_1p5__center.csv) · [单局 JSON 示例](../data/w03/metadata/mu_1p5__center.json)

汇总 `w3_suite.json` 记录预声明提交、正式运行提交、依赖版本、seed/原始抽样/施加值、39 局状态、九组阈值结果与两个低频网格；[`sha256_manifest.json`](../data/w03/sha256_manifest.json)是**正式运行时**生成的原始输出清单。后来补出的中位数表及其[来源证明](../data/w03/derived_side_speed_median_provenance.json)有单独 SHA-256，不倒改原始清单，不将派生文件伪称首次运行的原生列。运行脚本拒绝覆盖非空输出目录，异常发生时也应留下该条件的 `status=error`、异常类型/栈，而不是从固定分母中删除；本次正式运行实际是 `error_case_count=0`。下列命令是当前仓库的复现入口，**不建议直接指向已有非空的 `reports/data/w03/` 覆盖公开证据**：

```powershell
uv sync --locked --extra dev --python 3.12
.\.venv\Scripts\python.exe scripts/run_w3_suite.py --mode pilot --output-dir artifacts/w03_pilot_replay
.\.venv\Scripts\python.exe scripts/run_w3_suite.py --mode formal --output-dir artifacts/w03_formal_replay
.\.venv\Scripts\python.exe scripts/derive_w3_median_speed.py --input-dir artifacts/w03_formal_replay
.\.venv\Scripts\python.exe -m pytest -q tests/test_w3_contact.py
.\.venv\Scripts\python.exe -m ruff check src/touch_before_failure/w3_contact.py scripts/run_w3_suite.py tests/test_w3_contact.py
```

版本、浮点输出及 `mj_saveModel` 编译模型哈希只对所记录运行环境构成可核对证据；本报告**没有**把单机重放等同跨操作系统的逐字节复现，也没有把现有图像当作实物录像。[图像生成清单](../figures/w03/plot_manifest.json)将三条叠加图映射回具体逐步 CSV；图是辅助检查，原始 CSV/JSON 才是标签与结局的审计源。

本报告编写时单独执行聚焦检查：`python -m pytest -q tests/test_w3_contact.py` 得 **7 passed**，对 W3 源码、套件脚本和测试文件运行 Ruff 得 `All checks passed!`；报告内相对本地链接逐一解析，未发现断链。这些检查覆盖主要标签边界与接触点公式，但不能代替项目所有者手工复核或跨平台物理结果验证。

## 8. 实际发现、修正和仍未解决的技术问题

预正式代码审查发现四项实现问题，均在正式套件之前修正；这是**审查/测试发现**，不是捏造的正式运行异常：①最初逐点 schema 漏存两条切向基、四个有效摩擦分量与三个局部力矩，扩充后保存完整 frame/摩擦/六维力矩；②把未完成的在线高速前缀叫作 `TRANSIENT`，会将日后可能确认的事件过早判负，改为 `PENDING_CANDIDATE` 并令二值为 null；③低频可见性函数曾把不落固定网格的终止帧附加进去，可能夸大可见性，现只取固定切片；④双侧力门限失效与几何双侧接触丢失曾混写，现用两类 flag 与完整时间列表分别保存。另一个**实验配置陷阱**是只改物体摩擦却未改变 pad—object 有效摩擦；pilot 检查后正式矩阵改指垫参数并逐接触核验。**正式运行后的报告审计又发现**预声明的逐侧中位切速没有进入首次逐步 schema；这不是仿真报错，修正方式不是改写 39 局原始 CSV，而是从原逐点长表单独派生、逐行核对有效点计数/最大值并保存来源哈希。五局 pilot 没有观察到运行异常，不能编造 traceback；39 局正式套件也为 0 异常。[pilot 真实检查日志](../data/w03_pilot/validation_log.txt) · [派生证明](../data/w03/derived_side_speed_median_provenance.json) · [测试](../../tests/test_w3_contact.py)

开放问题仍然明确：MuJoCo 接触摩擦属于求解器的软约束近似，非零微速不一定是实物滑移；这里 `0.10 m/s × 10 步` 对阈值/窗口敏感；接触点会迁移，接触局部力及 Jacobian 相对速度均为仿真特权量。若 W5 用本标签训练模型，必须按**episode** 而非相邻帧随机切分，且不能把定义标签的同帧 `s_max` 当作预测输入制造标签泄漏。真正的“提前预警”还需另行预声明未来结局、严格正的提前时间、训练特征可用性和独立测试集；W3 的 13 个代理事件不能被改写成已验证的预测正确次数。[MuJoCo 官方慢滑/接触参数](https://mujoco.readthedocs.io/en/4.2.0/modeling.html) · [scikit-learn 官方分组交叉验证说明](https://scikit-learn.org/stable/modules/cross_validation.html#cross-validation-iterators-for-grouped-data) · [概念研究与文献边界](../../docs/w03_concept_research.md)

**外部资料核验日期：** 2026-12-25。本文技术定义引用 MuJoCo **4.2.0 版本**官方 API Types、API Functions、Modeling 和 Simulation 文档；柔性触觉对比引用 Dong 等人 **2018-10-31** 提交的原论文，未来分组验证引用 scikit-learn 官方文档。文献描述与本仓库 39 局结果的来源严格分开。
