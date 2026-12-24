# Touch Before Failure

**Contact-Aware Grasp Stability and Adaptive Manipulation**
面向未知质量与摩擦条件，研究两指夹爪如何发现滑移风险，并在不过度施力的前提下保持抓取。

> **项目状态（2026-12-24）：W1 技术任务提前完成。** 原计划 W1 为 2026-12-28—2027-01-03，八周计划终点为 2027-02-21；这里记录的是 12 月 24 日实际运行，不虚构未来的工作。当前只有可复现的 MuJoCo 刚体、关节、接触与摩擦实验，**没有**两指抓取、滑移预测、真实触觉数据或真实机器人结果。模拟接触代理信号不是真实触觉测量。

## 研究路线

`MuJoCo 基础 → 两指抓取任务 → 接触/滑移数据 → 规则控制基线 → 滑移预测 → 自适应控制 → OOD/消融 → 报告与展示`

详细日期和验收标准见 [`docs/plan.md`](docs/plan.md)。W1 的[实验报告](reports/weekly/week_01.md)、[技术报告](reports/weekly/week_01_technical_report.md)、[学习报告](reports/weekly/week_01_learning_report.md)和[官方资料检索/概念笔记](docs/w01_concept_research.md)分别记录实测、实现原理、学习流程和资料依据。首个任务见 [GitHub Issue #1](https://github.com/zenggs05/touch-before-failure/issues/1)。

## 快速开始（Windows PowerShell）

已在本机以 Python 3.12.13 / MuJoCo 4.2.0 验证。`uv.lock` 固定了已验证的依赖解析结果。本机系统 `python` 默认可能指向 3.13，因此优先显式选择 3.12。以下命令从项目根目录运行，不要求修改 PowerShell 的脚本执行策略：

```powershell
uv sync --locked --extra dev --python 3.12
.\.venv\Scripts\python.exe -c "import mujoco; print('MuJoCo', mujoco.__version__)"
.\.venv\Scripts\python.exe scripts/smoke_test.py --output-dir artifacts/w01
.\.venv\Scripts\python.exe scripts/run_friction_sweep.py --output-dir artifacts/w01
.\.venv\Scripts\python.exe scripts/run_w1_suite.py --output-dir artifacts/w01
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe -m ruff check src scripts tests
```

如未安装 `uv`，先确认 `python --version` 显示 **3.11 或 3.12**，再执行 `python -m venv .venv` 和 `.\.venv\Scripts\python.exe -m pip install -e ".[dev]"`；不要在未核对版本时直接沿用本机默认 `python`。

`artifacts/` 是本地生成目录，默认不提交 Git；本次把真实运行后核对的小型 [CSV/JSON](reports/data/w01/)、[图像](reports/figures/w01/)和 [MuJoCo 仿真视频](media/w01/sliding_demo.mp4)作为证据公开。**不要手填或伪造结果。** 视频需要可用的 OpenGL 渲染环境；无渲染环境时数值实验仍可执行。

2026-12-24 的实测：位置反馈目标 `0.150 m`、末状态 `0.147063 m`；速度反馈目标 `0.200 m/s`、末状态 `0.190437 m/s`；首次盒—地接触约 `0.090 s`；固定 `1.2 N` 推力下 μ=`0.2/0.4/0.8/1.2` 的末 x 分别为 `2.025392/1.043588/0.006870/0.004808 m`。三次同条件重放完全一致，9 项测试及 Ruff 检查通过。方法、时序修正、图和局限详见 [W1 实验报告](reports/weekly/week_01.md)。这仅是基础物理示例，不是抓取或滑移检测性能结果。

## W1 验收

1. 能从 Python 加载最小 MJCF，执行并记录仿真。
2. 能说明 `body`、`geom`、`joint`、`actuator`、接触与仿真时间步的含义。
3. 能让关节运动，并观察碰撞或接触。
4. 在其他条件相同时改变摩擦参数，用程序输出对比运动结果。
5. 记录复现命令、环境版本、真实运行证据与失败案例。

**W1 技术验收于 2026-12-24 提前完成。** 位置/速度控制由 Python PD/P 反馈计算力命令，经同一个 MJCF `<motor>` 输出，并非原生位置/速度 actuator。W1 不训练机器学习模型；未来的数据集和模型不会在尚未验证前声称有效。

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
