# W01-001: Setup MuJoCo Environment and Run First Simulation

## 目标

在 Windows PowerShell 上建立可复现的 Python/MuJoCo 环境，运行一个最小刚体仿真，并保存状态及实际运行证据。

## 任务

- [x] 显式选择 Python 3.12，创建虚拟环境（无需激活也可直接调用其中的解释器）。
- [x] 安装本仓库依赖并记录 Python、MuJoCo 与操作系统版本。
- [x] 从 Python 加载 MJCF，运行仿真，输出状态轨迹。
- [x] 在真实运行后保存截图和图像；注明生成命令和日期。
- [x] 完成 `reports/weekly/week_01.md` 中由预备记录扩展的完整 W1 技术实验报告。
- [x] 使用干净虚拟环境复跑，记录初次安装前的失败及修复过程。

## 验收

- [x] README 中的命令可以从项目根目录运行。
- [x] 生成的结果含仿真时间、位置/速度和运行配置，不是手填示例数据。
- [x] 提供能定位到代码和运行条件的证据文件。
- [x] 明确说明模拟接触信号不是实物触觉测量。

## W1 技术复核（原定 2026-12-28 起，实际于 2026-12-24 提前完成）

- [x] 按 README 从项目根目录运行三个入口脚本，以修正后的同步采样结果更新 CSV/JSON、图像；9 项测试及 Ruff 检查通过。
- [x] 回答 `docs/w01_mjcf_notes.md` 的四个自检问题，见 [W1 实验报告](../reports/weekly/week_01.md)。
- [x] 录制真实 MuJoCo 渲染的 [短视频](../media/w01/sliding_demo.mp4)：2026-12-24，`sliding_block.xml`，μ=0.4、1.2 N 自 0.2 s 起施加；不是实拍机器人实验。

项目所有者尚可在原定日期亲自复跑和讲解概念；这属于个人学习复核，不预写为已发生的活动。

## 结果记录

结果、方法、局限与 STAR 纠错记录见 [实验报告](../reports/weekly/week_01.md)、[技术报告](../reports/weekly/week_01_technical_report.md)、[学习报告](../reports/weekly/week_01_learning_report.md) 和 [官方资料检索](w01_concept_research.md)。W1 技术任务提前完成；没有抓取/滑移预测或真实触觉数据。
