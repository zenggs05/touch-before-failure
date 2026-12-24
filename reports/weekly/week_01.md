# Week 01 实验报告：MuJoCo 控制、碰撞与摩擦的可复现实验

> **计划周次：** 2026-12-28—2027-01-03。**实际执行：** 2026-12-24，提前完成原计划 W1 的技术任务；不声称在未来日期进行过实验。
>
> **边界：** 只有单轴关节和地面滑块，没有两指夹爪、真实触觉传感器、滑移预测或真实机器人实验。下述接触力均为仿真引擎代理量。

## 1. Objectives / 目标与验收

共享计划中的 W1 要求：搭建 GitHub/Python/MuJoCo 环境，自己创建 MJCF 刚体模型，理解 Body/Geom/Joint/Actuator、位置/速度控制、碰撞/接触/摩擦、时间步；用 Python 控制并保存状态；完成摩擦对照、绘图、视频和周报。本次完成情况如下：

| 原 W1 任务 | 可核对交付 | 实际边界 |
| --- | --- | --- |
| 环境与公开仓库 | `pyproject.toml`、`uv.lock`、README、[Issue #1](https://github.com/zenggs05/touch-before-failure/issues/1) | Python 3.12.13 / MuJoCo 4.2.0；无硬件。 |
| MJCF 刚体、关节、执行器 | `assets/mjcf/sliding_block.xml`、`joint_motor.xml` | 一个自由盒子、一个滑动关节，不是夹爪。 |
| Python 控制；位置和速度概念 | `run_joint_motor()`、`run_joint_feedback()`、[控制图](../figures/w01/joint_feedback.png) | 位置 PD/速度 P 是 Python 力反馈，仍使用同一 `<motor>`；不是原生 `<position>`/`<velocity>` actuator。 |
| 碰撞、接触、摩擦 | [落体逐步 CSV](../data/w01/drop_contact.csv)、[摩擦 JSON](../data/w01/friction_sweep.json) | 只筛选盒子—地面接触。 |
| 自动记录、绘图、视频 | 三个 `scripts/` 入口、公开 CSV/JSON/四张图和 [MP4](../../media/w01/sliding_demo.mp4) | 图像和视频来自实际 MuJoCo 状态，不是机器人录像。 |
| 复现与检查 | 9 项测试、Ruff、同条件三次重放 | 同机确定性检查不等于统计独立重复。 |

相关深入说明：[技术报告](week_01_technical_report.md)、[学习报告](week_01_learning_report.md)、[概念与官方资料检索](../../docs/w01_concept_research.md)。

## 2. Completed Tasks / 环境、实现与复现

2026-12-24 在 Windows 11 (`Windows-11-10.0.26300-SP0`) 上运行 Python 3.12.13、MuJoCo 4.2.0；视频编码使用锁定的 `imageio-ffmpeg 0.8.2`。`artifacts/w01/` 是 Git 忽略的本地自动输出；仓库内的 [`reports/data/w01/`](../data/w01/) 为核对后从同版真实运行复制的 CSV/JSON，小型图在 [`reports/figures/w01/`](../figures/w01/)，视频在 [`media/w01/`](../../media/w01/)。参数与生成时间见 [w1_suite.json](../data/w01/w1_suite.json)。公开副本没有人工手填或改写结果。

从项目根目录复现：

```powershell
uv sync --locked --extra dev --python 3.12
.\.venv\Scripts\python.exe scripts/smoke_test.py --output-dir artifacts/w01
.\.venv\Scripts\python.exe scripts/run_friction_sweep.py --output-dir artifacts/w01
.\.venv\Scripts\python.exe scripts/run_w1_suite.py --output-dir artifacts/w01
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe -m ruff check src scripts tests
```

三脚本依次运行最小模型、四摩擦扫描、反馈/落体/重放/视频。无 OpenGL 的机器可能无法渲染图像/视频，但数值 CSV 可独立检查。W1 无随机初始化，因此未设随机种子；后续加入扰动时必须记录种子与实际抽样参数。

## 3. Implementation / 模型、控制与测量约定

`joint_motor.xml`：`0.2 kg` 的 `carriage` 用 x 向 `slider` 关节运动，`drive` 是力电机，时间步 `0.002 s`。开环实验运行 `0.6 s`，前半段输入 `0.25 N`，后半段零输入。位置/速度反馈各运行 `0.8 s`，在同一力电机上计算：

```text
位置：u = clip[6·(0.15−q)−1.8·v, −1, 1] N
速度：u = clip[2·(0.20−v), −1, 1] N
```

`q` 是 m、`v` 是 m/s；位置模式的系数分别为 `6 N/m` 和 `1.8 N·s/m`，速度模式系数为 `2 N·s/m`。它们是 Python 闭环力控制，**不是瞬间赋值 `qpos/qvel`**。每行保存目标、实测、误差、命令与执行器力，便于检查闭环过程而非只看终点。

`sliding_block.xml`：质量 `0.2 kg`、盒半高 `0.04 m`、初始中心高 `0.08 m`，重力 `9.81 m/s²`。落体实验关闭水平推力，运行 `0.25 s`、每 `0.002 s` 采样。摩擦实验运行 `1.2 s`（600 步），从 `t≥0.2 s` 的步前给盒子世界系 +x `1.2 N` 外力；仅改变滑块表面的**滑动摩擦** `μ=0.2/0.4/0.8/1.2`，每 10 步采一次。滑块 `priority=1` 高于地面 `priority=0`，故本接触使用滑块面的摩擦参数，而非两表面简单平均。[MuJoCo Modeling](https://mujoco.readthedocs.io/en/4.2.0/modeling.html#contact-parameters)

每次 `mj_step` 后，在采样前调用 `mj_forward`：同一 CSV 行的 `time/qpos/xpos/contact` 因此对应**积分后状态**。脚本只选 `block_geom`—`ground` 接触；`normal_force_n` 为各局部法向分量之和，`tangential_force_n` 为各局部二维切向力**模长**之和。两列都是观察用模拟标量，**不是世界系净力或真实触觉读数**。[MuJoCo Simulation](https://mujoco.readthedocs.io/en/4.2.0/programming/simulation.html) · [API Functions](https://mujoco.readthedocs.io/en/4.2.0/APIreference/APIfunctions.html)

## 4. Experiments & Results / 运行结果

### A. 开环、位置反馈与速度反馈

| 模式 | 目标/输入 | 时长 | 末状态 | 末误差 |
| --- | ---: | ---: | ---: | ---: |
| 开环力电机 | 前 0.3 s 给 0.25 N | 0.6 s | 位置 `0.150784 m` | 无位置目标 |
| Python 位置 PD + 力电机 | 目标 `0.150 m` | 0.8 s | 位置 `0.147063 m` | `0.002937 m` |
| Python 速度 P + 力电机 | 目标 `0.200 m/s` | 0.8 s | 速度 `0.190437 m/s` | `0.009563 m/s` |

![位置和速度目标与实测轨迹](../figures/w01/joint_feedback.png)

位置反馈在当前参数下接近目标位置；速度反馈接近目标速度，但不意图停在某个位置。末误差非零，不可把一次运行写成普遍收敛定理。原始 [位置 CSV](../data/w01/joint_position_control.csv)、[速度 CSV](../data/w01/joint_velocity_control.csv) 与图对应。

### B. 自由落体、首次碰撞和时间对齐

| 指标 | 实测 |
| --- | ---: |
| 首次盒—地接触时间 | `0.090 s` |
| 首接触 `contact.dist` | `−0.0006134 m` |
| 首接触法向力代理量 | `20.83356 N` |
| `0.25 s` 末盒中心高度 | `0.039927 m` |

![盒中心高度与法向接触代理量](../figures/w01/drop_contact.png)

无阻力自由落体量级估计 `sqrt(2×(0.08−0.04)/9.81)≈0.0903 s`，与首次采样接触时间接近。`contact.dist` 略负表示离散软接触中首次检测时有小几何穿入；`20.83 N` 是模拟接触瞬时采样值，**不是硬件撞击测量**。测试逐行核对 `qpos` 与步后 `xpos`，并检查接触前一行 `z>0.04 m`、首接触行 `z<0.04 m`。

### C. 仅改变摩擦参数的对照

| 滑动摩擦 μ | `t=1.2 s` 的盒中心 x（m） |
| ---: | ---: |
| 0.2 | 2.025392 |
| 0.4 | 1.043588 |
| 0.8 | 0.006870 |
| 1.2 | 0.004808 |

![四种摩擦条件的 x 轨迹](../figures/w01/friction_comparison.png)

表来自 [friction_sweep.json](../data/w01/friction_sweep.json) 和四份 [CSV](../data/w01/friction_0.4.csv)（同目录按 μ 命名）。在固定推力和初始条件下，本模型的末 x 随 μ 增大而减小。理想化 `μmg` 量级约 `0.392/0.785/1.570/2.354 N`，而推力是 `1.2 N`，有助于预期低 μ 更易持续滑动；这**不是** MuJoCo 软接触轨迹的解析预测。高 μ 两组仍有非零小位移，不能报告为“绝对静止”。每条件只运行一次，不能做统计显著性或真实材质泛化结论。

### D. 重放、截图与真实渲染视频

在 `μ=0.4`、相同初始状态/参数下跑三次，记录的行完全一致，最大绝对数值差为 `0`，末 x 都是 `1.043587807 m`；这证明同机本配置可重放，**不是三个独立随机样本**。[W1 JSON](../data/w01/w1_suite.json) 和 [三份重放 CSV](../data/w01/replay_1.csv) 保留证据。

![t=0.25 s 的滑块中间帧](../figures/w01/sliding_block.png)

[MuJoCo 滑块仿真 MP4](../../media/w01/sliding_demo.mp4)：模型 `sliding_block.xml`，`μ=0.4`，`1.2 N` 水平推力从 `0.2 s` 起，21 帧真实 Renderer 画面覆盖 `t=0.002—0.8 s`，以 25 fps 编码，播放约 0.84 s；逐帧仿真时刻在 JSON 中。该 PNG 是 **`t=0.25 s` 中间帧**，不是 `1.2 s` 终点图片。视频不是手工动画，更不是机器人实拍。

## 5. Failures / 实际问题、修复与 STAR

1. **首次导入失败：** 预备测试时项目尚未以 editable 模式安装，出现 `ModuleNotFoundError`；安装 `-e ".[dev]"` 后修复，并在干净环境复跑。这是导入环境问题，不是物理实验的负结果。
2. **状态缓存错位：** 旧代码在 `mj_step` 后立即读 `data.xpos`，使新 `time/qpos` 搭配旧派生位置/接触。预备报告的旧 μ=0.4 末 x 是 `1.0394129 m`，修正为步后 `mj_forward` 后是 `1.0435878 m`；μ=0.2 由 `2.0173 m` 修正为 `2.025392 m`。差异主要来自**记录时序**，而非摩擦物理变化。不同采样间隔 `1/2/10/20/100/600` 步的终点一致，排除了当前脚本采样频率改轨迹的问题。旧值仅在这里保留作为纠错痕迹，主结果和公开数据均采用修正版。
3. **视频编码依赖：** 初始环境缺视频后端；补装并锁定 `imageio-ffmpeg 0.8.2` 后生成 MP4，解码检查 21 帧并目视首尾帧。没有把一张静图冒充视频。

**STAR — 排查一步时间错位**

- **S / Situation：** 摩擦表面上合理，但 `mj_step` 的计算/积分顺序提示日志行内部可能混合两个时刻。
- **T / Task：** 让同一行的位姿、接触力与时间戳可共同解释，并定位旧末 x 的差异。
- **A / Action：** 核对官方步进说明；采样前加入 `mj_forward`；逐步核对落体首次接触和 `qpos/xpos`；改变采样间隔复跑。
- **R / Result：** 首次接触记录为 `0.090 s`，μ=0.4 修正末 x `1.0435878 m`，9 项测试通过；明确旧数值应撤销。它验证的是**数据时序质量**，不是实际机器人触觉。

## 6. Discussion / 结论边界与自检

本机能加载并运行最小 MJCF；Python 能让关节运动；本组 PD/P 反馈分别接近给定位置/速度；盒子与地面产生接触；固定推力下摩擦参数改变轨迹；图、视频和数据互相可追溯。但没有两指抓取、真实触觉、滑移标签或分类器，也没有多随机种子统计。碰撞瞬间模拟接触力可能远高于静态 `mg`，不可把单帧值当成静态夹持力。

`docs/w01_mjcf_notes.md` 的四个自检答案：

1. 删除 `slider` 后，原 `drive` 不再有引用的传动目标/运动自由度，不能照旧使车沿 x 滑动；需重建模型而非只删标签。
2. `ground` 优先级 0、`block_geom` 优先级 1，本接触采用后者的摩擦参数。
3. `mj_contactForce` 前三分量按接触局部 x 法向、y/z 切向解释；各点局部框架可不同，不能直接把有符号切向分量加成世界系净力。
4. `1.2/0.002=600` 个仿真步；电脑较慢只增加墙钟耗时，不自动增大模型指定的仿真步长。

## 7. Next Week / 后续

W1 技术验收于 2026-12-24 **提前完成**。原定 2026-12-28—2027-01-03 可由项目所有者复核报告与视频，但不预写未来的复跑结果。W2 才构建双指 `PinchLift-v0` 与 reset/成功/失败判定；W3 才定义持续相对切向运动的滑移标签与 episode 数据，区分执行器输入、物体接触反力和真实传感器测量。
