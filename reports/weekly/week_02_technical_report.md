# Week 2 技术报告：PinchLift-v0 两指接触抬升任务

> **原计划周次：** 2027-01-04—2027-01-10。**实际技术操作：** 2026-12-25，按用户要求提前执行；第 1—6 天只是与原计划一一对应的工作包，详见[分日实做日志](../../docs/w02_daily_plan_and_log.md)，不是六个已经过去的自然日。
>
> **系统边界：** 本报告描述 MuJoCo 中一只简化两指平行夹爪、一个自由立方体和桌面的仿真。`PinchLift-v0` 是项目内任务名，目前不是 Gymnasium 注册环境；没有真实夹爪、实物触觉、滑移预测器或训练出的策略。第一人称学习过程另见[学习报告](week_02_learning_report.md)。

## 1. 为什么第二周要先建立“能抓、也能失败”的环境

W1 的自由盒子摩擦实验由脚本直接向盒子施加水平外力，验证了 MuJoCo 基础动力学、接触采样和对照流程，却不能叫抓取。W2 的最小技术断点是：**执行器只驱动夹爪的关节；自由物体只能因指尖与物体的动力学接触而离桌**。若抬升时直接改物体 `qpos` 或给它向上的 `xfrc_applied`，视频也可能好看，但任务验收失去可证伪性。模型、控制、记录和终止判据分别放在 [`pinch_lift_v0.xml`](../../assets/mjcf/pinch_lift_v0.xml) 与 [`w2_pinch_lift.py`](../../src/touch_before_failure/w2_pinch_lift.py)，由 [`test_w2_pinch_lift.py`](../../tests/test_w2_pinch_lift.py) 检查。

## 2. MJCF 运动学树、尺寸和坐标

世界坐标的 `+z` 为上、重力沿 `−z`；桌面是 `worldbody` 下静止的 box，中心高度 `0.02 m`、z 半尺寸 `0.02 m`，顶面 `z=0.04 m`。目标物体是**独立**的 `object` body，拥有 `<freejoint>`，盒半尺寸 `(0.018, 0.020, 0.020) m`、质量 `0.08 kg`；初始中心 `z=0.06 m`，即底部与桌面顶面相齐。若把物体错误地挂在夹爪的子 body 上，它随父体移动也会“升高”，却没有证明接触抓取。`geom size` 是半尺寸，不应把 `0.020 m` 误写成物体全高。[MuJoCo 官方 MJCF 运动学树](https://mujoco.readthedocs.io/en/4.2.0/modeling.html#kinematic-tree) · [XML Reference](https://mujoco.readthedocs.io/en/4.2.0/XMLreference.html)

夹爪树为 `gantry_x → gantry_z → left_finger/right_finger`：`approach_x` 是沿 `+x` 的水平滑动关节，初始 `−0.10 m`，向零位置接近；`lift_z` 沿 `+z` 抬升。左右指由各自横向 slide joint 驱动，轴分别为局部 `+y` 与 `−y`；因此相同的正闭合目标使两指**相向**运动。指尖仍是简单刚性 box，不存在五指耦合、柔性指腹、指尖力传感器或手眼定位。`gantry_x` 是活动 body，必须有合法质量和转动惯量：开发初次编译因缺少这些量报 `mass and inertia of moving bodies must be larger than mjMINVAL`，添加显式 `<inertial>` 后通过编译。该报错是操作记录，原始 stderr 未单独存档。

### 几何量不是图像像素量

指间净开口用两指 `geom_xpos` 的世界 y 坐标差，减去两侧指尖各自的 y 半厚度计算；当前初态预期 `0.094 m`。物体底部高度不简单取中心 z 减固定半高，而从物体姿态旋转矩阵 `R` 和半尺寸 `h` 计算轴对齐世界高度包围盒的半高 `Σ_j |R[2,j]| h_j`，再定义：

```text
object_bottom_z = object_center_z − Σ_j |R[2,j]| · half_size_j
clearance = object_bottom_z − table_top_z
```

这样物体轻微转动时也不会把中心高度误当离桌净空。它仍是 box 几何的计算量，不是视觉截图量，也不是对任意网格物体都通用的接触距离公式。

## 3. 四关节位置伺服：目标、限幅与物理作用路径

模型采用 MuJoCo 的 `<position>` actuator，而不是 W1 的 Python PD + `<motor>`。对滑动关节，`data.ctrl` 是位置**目标**（m），伺服依据位置/速度误差产生执行器输出；`ctrlrange` 限制输入目标范围，`forcerange` 限制输出力范围。当前参数如下，具体以版本化 MJCF 为准：[官方 XML Reference：position actuator](https://mujoco.readthedocs.io/en/4.2.0/XMLreference.html#actuator-position) · [Actuation](https://mujoco.readthedocs.io/en/4.2.0/computation/#actuation-model)

| 执行器 / joint | 运动含义 | `kp` | `kv` | `ctrlrange` (m) | `forcerange` (N) |
| --- | --- | ---: | ---: | --- | --- |
| `approach_servo` / `approach_x` | 水平接近 | 100 | 12 | `−0.15…0.15` | `−15…15` |
| `lift_servo` / `lift_z` | 整体抬升 | 200 | 18 | `0…0.18` | `−20…20` |
| `left_servo` / `left_close` | 左指向中线 | 400 | 12 | `0…0.04` | `−20…20` |
| `right_servo` / `right_close` | 右指向中线 | 400 | 12 | `0…0.04` | `−20…20` |

限幅防止控制目标和输出无界，但“某执行器允许 `20 N`”不等于“物体接触法向力恰为 `20 N`”。实际接触受关节误差、力限制、摩擦、物体质量、求解器和其他接触影响。CSV 中的 `actuator_force` 是 `mj_forward` 后**当前新状态**的瞬时计算值，不是刚完成积分步内的平均力，更不是实物测力仪读数。当前代码没有把多接触局部力直接相加当世界系净力；W3 若使用接触力，需要按各接触坐标系和作用对象重新定义。[官方 `mj_contactForce` API](https://mujoco.readthedocs.io/en/4.2.0/APIreference/APIfunctions.html)

## 4. 可观察状态机，而非固定时间播放动画

| 阶段 | 本阶段输入目标（接近、抬升、左闭合、右闭合；m） | 转移条件 | 本阶段超时 |
| --- | --- | --- | ---: |
| `APPROACH` | `(0, 0, 0, 0)` | `|approach_x| < 0.004 m`，进入闭合 | `1.2 s` → `GRASP_TIMEOUT` |
| `CLOSE_GRIPPER` | `(0, 0, 0.030, 0.030)` | 左右指—物 contact **分别**存在，进入抬升 | `1.0 s` → `GRASP_TIMEOUT` |
| `LIFT_OBJECT` | `(0, 0.135, 0.030, 0.030)` | 物体底部离桌 `≥0.035 m` 且双侧接触，进入保持 | `1.1 s` → `OBJECT_DROPPED` |
| `HOLD_OBJECT` | 同上 | 持续 `0.4 s` 保持双侧接触与净空，末端附加居中、无桌面接触条件 | 条件失效 → `OBJECT_DROPPED` |

每个阶段切换记录前一阶段 `EXIT` 的原因、持续仿真时长，以及下一阶段 `ENTER` 时刻；终止另记 `TERMINAL`。轨迹中的 `command_phase` 是本次 `mj_step` **实际应用命令**所属阶段，`phase` 是步后判断完成之后所属阶段；在切换行，两列故意可能不同。把二者混为一谈，会让图上似乎“尚未给抬升命令物体就开始抬升”。[官方 Simulation loop](https://mujoco.readthedocs.io/en/4.2.0/programming/simulation.html#simulation-loop)

## 5. 接触筛选与互斥终止标签

每次 `mj_forward` 后，程序根据**具名 geom ID 成对**遍历 `data.contact`：左指—物、右指—物、物—桌和非预期的指/掌—桌或掌—物。整个场景 `ncon>0` 可能只来自物—桌，不能证明抓住；即使有左右接触，也必须看物体是否随机构离桌并在保持窗中未掉落。接触是 MuJoCo 计算的仿真代理信号，不等同于触觉像素。[官方 Computation：碰撞与接触](https://mujoco.readthedocs.io/en/4.2.0/computation/#collision-detection)

终止采用固定优先顺序：先检查非预期几何体碰撞并报 `COLLISION_FAILURE`；再按当前阶段检查转移或超时。`SUCCESS` 只可能在保持结束时给出：本次 episode 曾有双侧接触和有效抬升、保持每一步未丢失双侧接触或 `0.035 m` 净空，末端两侧仍接触、没有物—桌接触，且物体 x 相对支架 `<0.025 m`、y 偏移 `<0.03 m`。抬升到时仍未达高度称 `OBJECT_DROPPED`，它是任务失败标签，不表示一定观察到了“先举起后落地”的完整过程。接近/闭合未满足条件或全局最大步数用尽称 `GRASP_TIMEOUT`。阈值是本教学任务的**操作定义**，不是通用抓取质量指标。

## 6. reset、采样时序与实验可复核性

`reset(object_xy)` 调用 `mj_resetData`，仅在新 episode 的初始边界写夹爪 joint、自由物体位置和单位四元数，清零速度、设置初始 `ctrl`，再调用 `mj_forward` 形成合法派生状态。之后每一步只改变四个执行器的 `ctrl`：`mj_step → mj_forward → observe → 判断阶段/终止 → 可选记录/渲染`。第二个 `mj_forward` 不推进仿真时间，但让 `time/qpos/xpos/contact` 的记录与当前新状态对齐，避免 W1 曾识别出的步后缓存错位。测试会比对回调、CSV 与 `data.time/xpos`。`reset` 会清空阶段事件、曾有双侧接触和已抬升标志；同一初态两次逐行相同才可称本机当前设置下可重放。[官方 reset/forward API](https://mujoco.readthedocs.io/en/4.2.0/APIreference/APIfunctions.html) · [Simulation：状态与控制](https://mujoco.readthedocs.io/en/4.2.0/programming/simulation.html#state-and-control)

固定初态重复十次是**确定性回归**，不是十个独立随机样本。扰动测试须预先在脚本中锁定初始 `(x,y)` 条件，仍保留同一控制律与物理参数；即便全部成功，也只说明这些离散条件在当前模型下通过，不能估算真实机器人抓取率或统计显著性。禁闭合、禁抬升、降低掌部安装高度等测试是**可控故障注入**，用来检验终止分支和物理路径，不是自然采样的失败比例。

## 7. 正式运行结果与失败机制

最终公开的 suite 于 **2026-12-25 09:13:59 +08** 生成。固定初态十次全部达到 `SUCCESS`，每次 `0.906 s` 终止、末净空 `0.112029 m`，十份各 51 行轨迹逐行完全相同。它是本机本版本的确定性回归，不是十个独立随机样本。基线阶段进入时刻为仿真 `0 / 0.386 / 0.456 / 0.506 s`，四阶段持续 `0.386 / 0.070 / 0.050 / 0.400 s`；末行仍有左右双侧接触、已无桌面接触。具体见 [`fixed_01.csv`](../data/w02/fixed_01.csv) 与 [`w2_suite.json`](../data/w02/w2_suite.json)。

脚本在正式运行前预声明了八个物体初始 `(x,y)` 坐标，且只在十次固定回归都通过时才执行。八个条件中七个成功，`(+0.025,+0.015) m` 这个原模型偏置条件报 `OBJECT_DROPPED`。它在 `0.468 s` 有过双侧接触，`0.522 s` 左侧先失去接触，`0.542 s` 双侧都失去；采样最高净空 `0.031571 m`，低于 `0.035 m` 的进入保持阈值，随后落回桌面，`1.568 s` 抬升超时。故障机制更接近“偏置接触短暂成立但持续约束不足”，不能写作“从未抓到”或“已经稳定保持后才掉落”。单次坐标扫描也不足以估计分布上的鲁棒成功率。[失败原始轨迹](../data/w02/perturb_diag_plus_25_15mm.csv) · [扰动图](../figures/w02/perturbation_outcomes.png)

另有三组**明确标记为故障注入**的判据验证：闭合目标设零得到 `GRASP_TIMEOUT`（`1.386 s`）；抬升目标设零得到 `OBJECT_DROPPED`（`1.556 s`）；在编译前把掌部局部 z 下移 `0.075 m`，真实 MuJoCo contact 使 `COLLISION_FAILURE` 在 `0.122 s` 触发。它们证明三个失败分支可由物理/控制条件触发，不进入八个原模型扰动的性能分母。独立空载闭合诊断中两指在 `0.300 s` 内从 `0.094 m` 净开口闭至 `0.034002 m`，且无物体接触，支持关节轴和对称控制符号的核验。[三条故障轨迹目录](../data/w02/) · [空载闭合 CSV](../data/w02/unloaded_closure.csv)

## 8. 证据链、复现与未解决的限制

公开的 [`reports/data/w02/`](../data/w02/) 包含完整 `w2_suite.json`、空载/固定十次/扰动八次/故障三次共 22 份 CSV、运行检查日志及逐文件 SHA-256 [发布清单](../data/w02/publication_manifest.json)。四张图在 [`reports/figures/w02/`](../figures/w02/)；[仿真视频](../../media/w02/pinch_lift_baseline.mp4)为 `640×480`、H.264、`50 fps`，46 帧对应仿真 `0.002—0.902 s`，在生成时与基线 CSV 精确重放比对。最后视频采样帧不是 `0.906 s` 的终止帧，判据要看 CSV/JSON。发布清单对本地源文件与公开副本逐个核对 SHA-256；[检查日志](../data/w02/validation_log.txt)记录原命令和结果。

```powershell
uv sync --locked --extra dev --python 3.12
.\.venv\Scripts\python.exe scripts/run_w2_suite.py --output-dir artifacts/w02
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe -m ruff check src scripts tests
.\.venv\Scripts\python.exe scripts/publish_w2_evidence.py --source artifacts/w02
```

本机最终检查为全仓库 **20 passed**（W1 9 + W2 11），Ruff `All checks passed!`。另从提交 `427a437` 独立检出并用锁定依赖复跑：模型原始 SHA-256、21 条 episode 汇总与预声明扰动矩阵一致，22 份 CSV、4 张 PNG 和 1 个 MP4 共 27 个生成输出与本地正式副本逐字节一致。首次从 `5b497ff` 检出时，22 CSV 虽一致，Windows 换行转换却使 MJCF 原始文件哈希不符；通过 [`.gitattributes`](../../.gitattributes) 固定 LF 后才解决。详见[第 6 天实做日志](../../docs/w02_daily_plan_and_log.md)。这支撑**同一台 Windows 主机上的干净检出复现**，不支撑跨平台字节一致，也**不支撑**未知物体、未知质量/摩擦、实物夹爪或触觉传感器的泛化结论。W3 才应以指—物相对切向运动与接触持续性定义滑移事件，明确坐标系、采样率和标签误差；W2 的 `OBJECT_DROPPED` 不是提前预测标签。项目所有者亲自复跑与解释的学习验收仍需由本人进行，不能由自动测试或助手书写的第一人称稿代替。
