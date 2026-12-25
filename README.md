# Touch Before Failure

**Contact-Aware Grasp Stability and Adaptive Manipulation**
面向未知质量与摩擦条件，研究两指夹爪如何发现滑移风险，并在不过度施力的前提下保持抓取。

> **项目状态（2026-12-25）：W1—W3 的仿真技术任务提前执行。** 原计划 W1 为 2026-12-28—2027-01-03、W2 为 2027-01-04—01-10、W3 为 2027-01-11—01-17，八周计划终点为 2027-02-21；以下结果来自 12 月 24/25 日的真实提前运行，不虚构未来日期。现在有基础物理实验、简化两指夹爪仿真和**接触点相对切速代理数据管线**；**仍没有**经验证的掉落前滑移预测、真实触觉数据、真实机器人实验或未知物体泛化结论。模拟接触代理不是真实触觉测量，项目所有者亲自复核仍待进行。

## 研究路线

`MuJoCo 基础 → 两指抓取任务 → 接触/滑移数据 → 规则控制基线 → 滑移预测 → 自适应控制 → OOD/消融 → 报告与展示`

详细日期和验收标准见 [`docs/plan.md`](docs/plan.md)。W1 的[实验报告](reports/weekly/week_01.md)、[技术报告](reports/weekly/week_01_technical_report.md)、[学习报告](reports/weekly/week_01_learning_report.md)和[概念笔记](docs/w01_concept_research.md)记录基础实验。W2 按[原计划第 1—6 天的计划/实做日志](docs/w02_daily_plan_and_log.md)分组，原计划日期与实际操作日期分列；其[实验报告](reports/weekly/week_02.md)、[技术报告](reports/weekly/week_02_technical_report.md)、[学习报告](reports/weekly/week_02_learning_report.md)和[概念/论文查证](docs/w02_concept_research.md)分别记录可核对证据、实现、助手第一人称操作稿与资料依据。W3 的[预声明](docs/w03_preregistration.md)、[分日计划/实做日志](docs/w03_daily_plan_and_log.md)、[实验报告](reports/weekly/week_03.md)、[技术报告](reports/weekly/week_03_technical_report.md)、[学习报告](reports/weekly/week_03_learning_report.md)和[概念研究](docs/w03_concept_research.md)分别限定规则、保留实际执行日期与负结果。W1/W2 对应 [GitHub Issue #1](https://github.com/zenggs05/touch-before-failure/issues/1) 和 [Issue #2](https://github.com/zenggs05/touch-before-failure/issues/2)；W3 已创建 [Issue #3](https://github.com/zenggs05/touch-before-failure/issues/3)，仓库内保留[任务清单](docs/github_issue_w03_001.md)。第一人称学习稿不表示项目所有者已亲手完成这些操作。

## 快速开始（Windows PowerShell）

已在本机以 Python 3.12.13 / MuJoCo 4.2.0 验证。`uv.lock` 固定了已验证的依赖解析结果。本机系统 `python` 默认可能指向 3.13，因此优先显式选择 3.12。以下命令从项目根目录运行，不要求修改 PowerShell 的脚本执行策略：

```powershell
uv sync --locked --extra dev --python 3.12
.\.venv\Scripts\python.exe -c "import mujoco; print('MuJoCo', mujoco.__version__)"
.\.venv\Scripts\python.exe scripts/smoke_test.py --output-dir artifacts/w01
.\.venv\Scripts\python.exe scripts/run_friction_sweep.py --output-dir artifacts/w01
.\.venv\Scripts\python.exe scripts/run_w1_suite.py --output-dir artifacts/w01
.\.venv\Scripts\python.exe scripts/run_w2_suite.py --output-dir artifacts/w02
.\.venv\Scripts\python.exe scripts/run_w3_suite.py --mode formal --output-dir artifacts/w03_replay
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe -m ruff check src scripts tests
```

如未安装 `uv`，先确认 `python --version` 显示 **3.11 或 3.12**，再执行 `python -m venv .venv` 和 `.\.venv\Scripts\python.exe -m pip install -e ".[dev]"`；不要在未核对版本时直接沿用本机默认 `python`。

`artifacts/` 是本地生成目录，默认不提交 Git；W3 运行脚本拒绝覆盖非空输出目录，若 `artifacts/w03_replay` 已存在，请改用另一个**新的空目录**。仓库中保存了真实运行后核对的 [W1 数据](reports/data/w01/)、[W2 数据](reports/data/w02/)、[W3 正式逐步/逐点数据与原运行 SHA-256 清单](reports/data/w03/)、[W1 图像](reports/figures/w01/)、[W2 图像](reports/figures/w02/)、[W3 图像](reports/figures/w03/)及 [W1](media/w01/sliding_demo.mp4)/[W2](media/w02/pinch_lift_baseline.mp4) MuJoCo 仿真视频。W3 **没有**实物或触觉视频。**不要手填或伪造结果。** 视频需要可用的 OpenGL 渲染环境；无渲染环境时可给 W2 suite 加 `--skip-video` 复现数值，但不能称已复现画面。

2026-12-24 的实测：位置反馈目标 `0.150 m`、末状态 `0.147063 m`；速度反馈目标 `0.200 m/s`、末状态 `0.190437 m/s`；首次盒—地接触约 `0.090 s`；固定 `1.2 N` 推力下 μ=`0.2/0.4/0.8/1.2` 的末 x 分别为 `2.025392/1.043588/0.006870/0.004808 m`。三次同条件重放完全一致，9 项测试及 Ruff 检查通过。方法、时序修正、图和局限详见 [W1 实验报告](reports/weekly/week_01.md)。这仅是基础物理示例，不是抓取或滑移检测性能结果。

## W1 验收

1. 能从 Python 加载最小 MJCF，执行并记录仿真。
2. 能说明 `body`、`geom`、`joint`、`actuator`、接触与仿真时间步的含义。
3. 能让关节运动，并观察碰撞或接触。
4. 在其他条件相同时改变摩擦参数，用程序输出对比运动结果。
5. 记录复现命令、环境版本、真实运行证据与失败案例。

**W1 技术验收于 2026-12-24 提前完成。** 位置/速度控制由 Python PD/P 反馈计算力命令，经同一个 MJCF `<motor>` 输出，并非原生位置/速度 actuator。W1 不训练机器学习模型；未来的数据集和模型不会在尚未验证前声称有效。

## W2：PinchLift-v0 仿真结果（2026-12-25 实际运行）

W2 新增独立自由立方体、桌面、水平接近/竖直抬升支架、左右两指和四个受限 `<position>` 执行器。状态机按**接近→双侧接触闭合→抬升→持续保持**转移；物体只在 reset 边界设置初态，动作阶段不直接瞬移或对它施加搬运外力。固定初态十次均 `SUCCESS`、每次 `0.906 s` 结束、末盒底离桌 `0.112029 m`，十份记录逐行一致——这是**确定性回归**，不是十个独立随机样本。预声明八个位置扰动中 **7 成功、1 失败**；`(+25,+15) mm` 偏置条件在抬升时失去双侧接触，未达到 `0.035 m` 净空阈值，最终落桌。故障注入还分别触发超时、抬升失败和非预期碰撞。数值、阈值、失败轨迹与局限见 [W2 实验报告](reports/weekly/week_02.md)。

W2 完整公开证据含 22 份 CSV、汇总 JSON、哈希清单、四张图和 46 帧 MuJoCo 仿真 MP4。当时本地检查 **20 项 pytest 通过**（W1 9 + W2 11）且 Ruff 通过。它只说明当前模型与这组条件下的结果；当时**尚未**做 W3 滑移代理。W2 的第 7 天（原计划 2027-01-10）保留给项目所有者本人复核，不提前写成已完成。

## W3：接触信号与滑移代理（2026-12-25 实际运行）

W3 在 W2 控制器上按 `0.002 s` 物理步提取具名左右指垫—物体接触点，保存接触局部六维力/力矩、实际有效摩擦、同一世界接触点的 Jacobian 相对切速、逐侧聚合与在线/离线标签。正式运行前固定了 13 个位置 × 指垫滑动摩擦 `1.5/0.6/0.2` 的 **39 局**、双侧各 `0.05 N` 力门限及 `0.10 m/s` 连续 10 步的主规则；另有 5 局独立 pilot，不混入分母。正式结果 **39/39 完成、0 执行异常、12 SUCCESS、27 OBJECT_DROPPED**，主规则共 13 个事件，均发生在 `μ=1.5` 档；低摩擦 26 局虽全部任务失败，却没有主规则事件。这说明代理与结局**不能互换**，更不构成掉落前预警成绩。参考[实验报告](reports/weekly/week_03.md)与[正式数据](reports/data/w03/w3_suite.json)。

正式逐步 CSV 原先遗漏了预声明中的逐侧**中位切速**；该字段随后仅由不改写的逐点原始数据生成[独立派生表](reports/data/w03/derived_side_speed_median.csv)，并保存[来源哈希与算法](reports/data/w03/derived_side_speed_median_provenance.json)。这不是重跑或修改标签。同机独立干净克隆复跑的 **79/79 份 CSV 字节一致**，[验证日志](reports/data/w03/validation_log.txt)说明源文本跨检出的 LF/CRLF 限制。完整仓库本地检查 **27 项 pytest 通过**且 Ruff 通过；第 7 天（原计划 2027-01-17）项目所有者本人复核仍未发生。W4 控制对比和 W5 模型训练尚无完成结果。

## 仓库结构

```text
assets/mjcf/                 MuJoCo 模型
src/touch_before_failure/   可复用的仿真/分析代码
scripts/                    可直接运行的实验入口
tests/                      自动化检查
docs/                       八周计划与 Issue 草稿
reports/weekly/             每周科研日志
reports/data/w01/           精选 W1 真实 CSV/JSON 证据
reports/figures/w01/        精选 W1 图像
media/w01/                  W1 仿真短视频
reports/data/w02/           W2 原始小型 CSV/JSON、验证日志和哈希清单
reports/figures/w02/        W2 轨迹/扰动图与仿真帧
media/w02/                  W2 真实仿真重放短视频
reports/data/w03/           W3 正式39局逐步/逐点数据、哈希、事后派生字段
reports/data/w03_pilot/     W3 独立诊断五局，不计入正式分母
reports/figures/w03/        W3 条件矩阵、阈值和三条原始轨迹叠加图
reports/final_report.md     最终报告骨架（未填结果）
artifacts/                  本地输出（Git 忽略）
```

## 科研与发布原则

- 可重复优先：记录代码、依赖版本、种子、物理参数和运行命令。
- 对照公平：策略之间使用一致的初始条件与评测协议。
- 数据防泄漏：后续按 episode 切分训练/验证/测试集，而不是随机分散相邻帧。
- 真实与模拟分开：MuJoCo 的接触力是物理引擎计算结果，不是实物触觉传感器数据。
- 保留负结果与局限，尤其是仿真到真实机器人之间的差距。
- 大规模原始数据、模型权重和视频不直接放进 Git 历史。

## 资料

- [MuJoCo 官方文档](https://mujoco.readthedocs.io/en/stable/)
- [MuJoCo Python 文档](https://mujoco.readthedocs.io/en/stable/python.html)

**许可证：** 尚待项目所有者选择；创建公开仓库也不等于授予他人开源许可。暂不附加 `LICENSE`。
