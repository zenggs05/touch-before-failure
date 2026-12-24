# Touch Before Failure

**Contact-Aware Grasp Stability and Adaptive Manipulation**
面向未知质量与摩擦条件，研究两指夹爪如何发现滑移风险，并在不过度施力的前提下保持抓取。

> **项目状态（2026-12-24）：预备阶段。** 八周计划从 2026-12-28 开始，到 2027-02-21 结束。当前仓库以 W1 的 MuJoCo 入门与可复现刚体实验起步；已在 Python 3.12.13 / MuJoCo 4.2.0 下运行预备实验，但**尚未完成 W1**，也没有滑移预测、真实触觉数据或真实机器人结果。不要将模拟接触代理信号称作真实触觉测量。

## 研究路线

`MuJoCo 基础 → 两指抓取任务 → 接触/滑移数据 → 规则控制基线 → 滑移预测 → 自适应控制 → OOD/消融 → 报告与展示`

详细日期和验收标准见 [`docs/plan.md`](docs/plan.md)。W1 模型元素与接触坐标系可先读 [`docs/w01_mjcf_notes.md`](docs/w01_mjcf_notes.md)。首个任务见 [GitHub Issue #1](https://github.com/zenggs05/touch-before-failure/issues/1)，正文也保存在 [`docs/github_issue_w01_001.md`](docs/github_issue_w01_001.md)。

## 快速开始（Windows PowerShell）

已在本机以 Python 3.12.13 / MuJoCo 4.2.0 验证。`uv.lock` 固定了已验证的依赖解析结果。本机系统 `python` 默认可能指向 3.13，因此优先显式选择 3.12。以下命令从项目根目录运行，不要求修改 PowerShell 的脚本执行策略：

```powershell
uv sync --locked --extra dev --python 3.12
.\.venv\Scripts\python.exe -c "import mujoco; print('MuJoCo', mujoco.__version__)"
.\.venv\Scripts\python.exe scripts/smoke_test.py --output-dir artifacts/w01
.\.venv\Scripts\python.exe scripts/run_friction_sweep.py --output-dir artifacts/w01
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe -m ruff check src scripts tests
```

如未安装 `uv`，先确认 `python --version` 显示 **3.11 或 3.12**，再执行 `python -m venv .venv` 和 `.\.venv\Scripts\python.exe -m pip install -e ".[dev]"`；不要在未核对版本时直接沿用本机默认 `python`。

`artifacts/` 是本地生成目录，默认不提交 Git；若要公开证据，请从实际运行结果中挑选小型图表，连同命令、版本与参数记录到 [`reports/weekly/week_01.md`](reports/weekly/week_01.md)。**不要手填或伪造结果。**

2026-12-24 的预备运行已生成关节运动与滑块轨迹 CSV，以及摩擦对比 JSON/图像；实际数值和方法记录在 [W1 科研日志](reports/weekly/week_01.md)。该运行仅是基础物理示例，不是抓取或滑移检测性能结果。

## W1 验收

1. 能从 Python 加载最小 MJCF，执行并记录仿真。
2. 能说明 `body`、`geom`、`joint`、`actuator`、接触与仿真时间步的含义。
3. 能让关节运动，并观察碰撞或接触。
4. 在其他条件相同时改变摩擦参数，用程序输出对比运动结果。
5. 记录复现命令、环境版本、真实运行证据与失败案例。

W1 不训练机器学习模型；未来的数据集和模型不会在尚未验证前声称有效。

## 仓库结构

```text
assets/mjcf/                 MuJoCo 模型
src/touch_before_failure/   可复用的仿真/分析代码
scripts/                    可直接运行的实验入口
tests/                      自动化检查
docs/                       八周计划与 Issue 草稿
reports/weekly/             每周科研日志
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
