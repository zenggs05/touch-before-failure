# W1 学习笔记：从两个 MJCF 模型认识 MuJoCo

本项目第一周只研究仿真基础。`assets/mjcf/joint_motor.xml` 用于关节驱动实验；`assets/mjcf/sliding_block.xml` 用于刚体接触与摩擦实验。两者均为**仿真模型**，并未连接真实机器人或触觉传感器。

## 模型元素

| 元素 | 作用 | 本项目中的例子 |
| --- | --- | --- |
| `<worldbody>` / `<body>` | `worldbody` 是静止的世界根节点；`body` 承载运动部件 | `sliding_block.xml` 中的 `block` 可以运动，`ground` 属于世界 |
| `<geom>` | 定义形状、碰撞和物理属性，也可设置外观 | `block_geom` 是有质量的盒子，`ground` 是平面 |
| `<joint>` / `<freejoint>` | 定义物体相对父节点的运动自由度 | `joint_motor.xml` 的 `slider` 只能沿 x 轴平移；`block_free` 允许滑块自由平移与旋转 |
| `<actuator>` | 接收控制输入并对关节施力 | `drive` 电机作用在 `slider` 上；Python 脚本通过 `data.ctrl[0]` 控制它 |

`joint_motor.xml` 没有桌面接触：它用来观察输入驱动力后 `qpos`（关节位置）、`qvel`（关节速度）如何变化。`sliding_block.xml` 没有电机：滑块先在重力下落到地面，再由脚本对 `block` 设置 `data.xfrc_applied[block_id, 0]`，沿世界坐标系的 +x 方向施加水平笛卡尔力。别把这种外力与电机的 `data.ctrl` 混为一谈。[MuJoCo XML Reference](https://mujoco.readthedocs.io/en/stable/XMLreference.html) · [API Types：`mjData`](https://mujoco.readthedocs.io/en/stable/APIreference/APItypes.html)

## 接触、摩擦与时间步

MuJoCo 在 `mj_step(model, data)` 中推进物理状态。两个模型都设置 `timestep="0.002"`，即每步仿真时间为 2 ms；**仿真时间**不等于程序实际运行的墙钟时间。滑块实验运行 1.2 s，约为 600 个仿真步。每步可查看 `data.ncon` 和 `data.contact`，但其中可能包含与目标无关的接触；当前代码只统计 `block_geom` 与 `ground` 的接触。[MuJoCo Python](https://mujoco.readthedocs.io/en/stable/python.html) · [Simulation](https://mujoco.readthedocs.io/en/stable/programming/simulation.html)

`mj_contactForce(model, data, contact_index, wrench)` 给出该接触点**局部接触坐标系**中的 6 维力/力矩：第 0 分量沿接触法向（局部 x 轴），第 1、2 分量沿切向（局部 y、z 轴）。不同接触点的局部轴可能不同，不能未经坐标变换就把有符号的分量当作世界坐标系向量相加。当前 W1 脚本分别累加法向力与切向力的**大小**，只是便于观察的接触代理量，不是力传感器实测值，也不是严格的合力向量。[API Functions：`mj_contactForce`](https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html) · [Computation：Contact](https://mujoco.readthedocs.io/en/stable/computation/)

`geom` 的 `friction="slide spin roll"` 依次给出滑动、扭转和滚动摩擦系数。`sliding_block.xml` 中滑块 `priority="1"`、地面 `priority="0"`：两者接触时，高优先级滑块的摩擦参数决定该接触的参数，而不是简单平均两者。`run_sliding_block()` 在加载模型后只修改 `model.geom_friction[block_geom_id, 0]`，因此摩擦扫描真正改变的是滑块面的**滑动**摩擦系数；其余模型和施力条件不变。这一设定是教学实验参数，不能直接解释为某种现实材料的测量值。[Modeling：Contact parameters](https://mujoco.readthedocs.io/en/stable/modeling.html)

## 自检问题

1. `joint_motor.xml` 的滑块如果删掉 `<joint>`，`drive` 电机还能使它沿 x 轴运动吗？为什么？
2. `sliding_block.xml` 中 `ground` 与 `block_geom` 的 `priority` 分别是多少？当前两者接触时哪个 `geom` 的摩擦系数占优？
3. `mj_contactForce` 的前三个力分量分别沿什么方向？为什么不能直接把不同接触点的切向分量相加？
4. `timestep="0.002"`、仿真时长 1.2 s 对应约多少步？若计算机运行较慢，会改变仿真时间步长吗？
