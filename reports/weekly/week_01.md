# Week 01 Research Log

**计划周次：** 2026-12-28—2027-01-03
**状态：** 尚未完成；以下是 2026-12-24 提前执行的预备实验，不代替 12 月 28 日开始的正式 W1 验收。

## 1. Objectives / 目标

- 能独立运行 MuJoCo、创建最小 MJCF、从 Python 控制关节、观察接触与摩擦效应。

## 2. Completed Tasks / 已完成

2026-12-24 预备阶段：初始化本地 Git 仓库，并在项目所有者确认后创建公开 GitHub 仓库与 [Issue #1](https://github.com/zenggs05/touch-before-failure/issues/1)；建立了最小关节电机和自由滑块 MJCF，创建 Python 仿真、CSV/JSON 输出及摩擦参数对照脚本。Windows 本地的 Python 3.12.13 / MuJoCo 4.2.0 环境中，最小仿真和渲染均成功；自动化测试为 5 个通过，Ruff 检查通过。官方 `python -m mujoco.viewer --mjcf=assets/mjcf/sliding_block.xml` 启动后持续运行 5 秒且未输出错误，随后主动终止，仅作为启动检查。另在 `artifacts/clean_venv` 创建干净虚拟环境，从项目元数据重新安装后复跑，5 项测试及两个脚本均通过且数值一致。

## 3. Implementation / 实现

模型：`assets/mjcf/joint_motor.xml`、`assets/mjcf/sliding_block.xml`。脚本：`scripts/smoke_test.py`、`scripts/run_friction_sweep.py`；核心实现：`src/touch_before_failure/w1_simulation.py`。

从项目根目录复现（已安装本项目开发依赖的虚拟环境）：

```powershell
.\.venv\Scripts\python.exe scripts/smoke_test.py --output-dir artifacts/w01
.\.venv\Scripts\python.exe scripts/run_friction_sweep.py --output-dir artifacts/w01
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe -m ruff check src scripts tests
```

本次预备实验发生在首次 Git 提交之前，因此没有对应的提交号；代码和环境配置在首次发布前又通过测试。输出目录 `artifacts/` 被 Git 忽略。

## 4. Experiments / 实验设计

最小滑块实验使用 0.2 kg 刚体，MuJoCo 时间步 `0.002 s`，每次仿真 `1.2 s`；从 `t=0.2 s` 起对滑块施加世界坐标系 +x 方向的 `1.2 N` 水平力。仅改变滑块接触面的滑动摩擦系数 `μ∈{0.2, 0.4, 0.8, 1.2}`，其他参数和初始状态保持相同。每个条件目前只运行一次；实验没有随机扰动，因此未设置随机种子。此处不是统计显著性或泛化测试。

## 5. Results / 结果

由程序生成的 `artifacts/w01/friction_sweep.json` 记录：

| 滑动摩擦系数 μ | 1.2 s 时滑块 x 坐标（m） |
| ---: | ---: |
| 0.2 | 2.0173 |
| 0.4 | 1.0394 |
| 0.8 | 0.0069 |
| 1.2 | 0.0048 |

`artifacts/w01/summary.json` 还记录关节电机实验末位置为 `0.15078394 m`，μ=0.4 时滑块末位置为 `1.03941290 m`；仿真观测到滑块与地面接触，渲染帧成功。原始轨迹在同目录的 CSV 文件中。

真实运行图像证据：[滑块仿真截图](../figures/w01/sliding_block.png) · [摩擦轨迹对比图](../figures/w01/friction_comparison.png)。**滑块截图取自 `t=0.25 s` 的中间帧**，不是 `t=1.2 s` 的最终状态；末位置以 JSON/CSV 数据为准。图像由实际仿真/绘图程序生成，选出的两张图为本仓库保留的小型证据文件。

## 6. Failures / 失败案例

初次执行测试时，因尚未将本项目以 editable 模式安装到虚拟环境而出现 `ModuleNotFoundError`；运行 `uv pip install --python .venv\Scripts\python.exe -e ".[dev]"` 后修复。干净虚拟环境复跑已成功。尚未实施正式 W1 的更多关节、碰撞与接触实验，也未进行统计重复试验；这些仍是后续任务。

## 7. Discussion / 讨论

在当前单次、确定性设置下，所记录的滑块水平位移随设置的摩擦系数升高而减小。这仅说明该 MJCF 示例对摩擦参数敏感，不能推论抓取成功率、滑移检测效果或真实世界表现。接触力是 MuJoCo 物理引擎的代理量，不是真实触觉传感器读数。

## 8. Next Steps / 接下来

正式 W1（2026-12-28 起）继续学习 MJCF 元素、关节控制、接触与摩擦，检查不同条件的可重复性，补充运行视频。达到 W1 验收后，W2 再构建 `PinchLift-v0` 两指夹爪与抬升任务。
