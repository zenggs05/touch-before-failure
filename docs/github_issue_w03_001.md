# W03-001: Audit Contact Signals and Slip-Proxy Episodes

> **原计划：** 2027-01-11—01-17。**实际技术执行与发布：** 2026-12-25（Asia/Shanghai），按项目所有者要求提前执行。下列勾选只表示助手操作产生了可核对的代码/数据/测试，**不表示**项目所有者已经亲手完成第 7 天学习复核；远端已创建 [GitHub Issue #3](https://github.com/zenggs05/touch-before-failure/issues/3)。本文件保留仓库内的任务清单，远端 Issue 正文的链接指向已公开仓库。

## 目标与边界

在 W2 两指抓取环境中，每个 `0.002 s` 物理步后保存左右指垫—物体接触点的局部接触力和同一世界接触点的相对切向速度；按运行前固定规则建立可审计的**仿真滑移代理**与 episode 数据管线，保留无事件、掉落、接触失效和实现缺口。`SLIP_PROXY` 不是柔性触觉初始滑移真值，也不是掉落前预测成绩。

## 技术任务（公开证据）

- [x] 在正式运行前写入[W3 预声明](w03_preregistration.md)：13 个位置 × 指垫滑动摩擦 `1.5/0.6/0.2` = 39 个固定条件；`default_rng(20261225)` 仅抽样一次四个随机位置并保留原始/施加坐标；pilot 与正式结果分开。
- [x] 实现具名 pad—object contact pair 筛选，保存 `geom` 顺序、世界接触点、完整 frame、实际五维 `contact.friction`、solver 地址和六维局部力/力矩；不把执行器力或桌面接触混称指尖法向力。[实现](../src/touch_before_failure/w3_contact.py)
- [x] 用两侧 body 在**同一世界点**的 `mj_jac @ qvel` 差计算相对切向速度，按正法向力加权聚合；无有效双侧接触为 `NOT_EVALUABLE`，不填零当稳定。[技术报告](../reports/weekly/week_03_technical_report.md)
- [x] 主规则固定为左右各 `≥0.05 N`、切速 `≥0.10 m/s` 连续 10 个物理步；分列离线回填 onset 与在线最早确认时间，并运行九组预声明速度/窗口敏感性。[预声明](w03_preregistration.md) · [数据](../reports/data/w03/w3_suite.json)
- [x] 单独 pilot 5 局：验证仅改物体摩擦仍不改变本模型 pad—object 的实际有效摩擦，禁闭合局无指—物接触；正式 39 局每档均核对实际接触摩擦。[pilot 日志](../reports/data/w03_pilot/validation_log.txt)
- [x] 正式运行 39/39 局、0 异常：12 `SUCCESS`、27 `OBJECT_DROPPED`；13 个主代理事件均来自 `μ=1.5` 档，其中 12 局最终成功，低摩擦 26 局全部任务失败但没有主事件。结论是本标签**不等价**于掉落，不能据此宣称提前预警。[实验报告](../reports/weekly/week_03.md) · [正式汇总](../reports/data/w03/w3_suite.json)
- [x] 保留逐步 26,796 行、逐点 26,226 行、逐局元数据、原运行 119 文件 SHA-256 清单和五张图；比较同一 2 ms 轨迹每 5/10 步取样，短候选 170 段在 10/20 ms 网格分别漏采 98/129 段。[图表](../reports/figures/w03/) · [清单](../reports/data/w03/sha256_manifest.json)
- [x] 如实记录原逐步 CSV 遗漏预声明的逐侧**中位切速**：从不可改写的逐点 CSV 另行派生 26,796 行并保存输入/输出/脚本哈希；未更改原 39 局、主标签或阈值。[派生表](../reports/data/w03/derived_side_speed_median.csv) · [provenance](../reports/data/w03/derived_side_speed_median_provenance.json)
- [x] 全仓库本地 `pytest -q` **27 passed**，`ruff check src scripts tests` 通过；详见[分日实做日志](w03_daily_plan_and_log.md)、[实验报告](../reports/weekly/week_03.md)、[技术报告](../reports/weekly/week_03_technical_report.md)、[助手第一人称学习稿](../reports/weekly/week_03_learning_report.md)与[概念研究](w03_concept_research.md)。

## 仍待完成／不能代签

- [x] 已推送 `main` 至 [公开仓库](https://github.com/zenggs05/touch-before-failure)，核对第三周数据提交 `9540b6161de66b61b0f7465f21a9bb89818059fd`、正式 SHA-256 清单与实验报告文件，并确认 [Issue #3](https://github.com/zenggs05/touch-before-failure/issues/3) 为 `OPEN`。
- [ ] 项目所有者本人在实际日期复跑代表性 episode，解释接触 frame/局部力、手算 10 步连续窗，复核失败无主事件的案例，并按本人真实学习经历修订第一人称稿；原计划第 7 天 2027-01-17 尚未发生。
- [ ] W4 规则控制对照、W5 学习模型/独立测试、实物触觉与真实机器人实验属后续任务，不把本 Issue 的仿真代理结果冒充其性能。
