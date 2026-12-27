# 实验验证

## 环境与方法

实验在本机 Ubuntu VM 的 AGIMUS Humble 容器中运行。主机装有 Jazzy。容器沿用锁定的 Gazebo Fortress、Franka 模型、LFC 和数值库。对比使用 Franka Emika Panda（`fer`）、Gazebo 仿真时钟、原版默认初始配置 `[0, −0.78, 0, −2.35, 0, 1.57, 0.78]` rad 和对应模式的原版控制参数。实验关闭 GUI，OpenMP 与 OpenBLAS 各限制为一线程。负载较高时，仿真钟比墙钟慢。求解耗时比较也受 VM 并行负载影响。

```bash
./agimus-lite verify pd_plus --sim-seconds 10 --output experiments/runs/pd_plus.json
./agimus-lite verify mpc --sim-seconds 10 --output experiments/runs/mpc.json
./agimus-lite verify pick_place --timeout 310 --output experiments/runs/pick_place.json
./agimus-lite verify collision_avoidance --sim-seconds 45 --timeout 360 \
  --output experiments/runs/collision_avoidance.json
```

复用 `agimus-dev` 时，建议将 `--output` 指向该容器中的持久路径，再复制结果。验证脚本同时保存 launch 日志。加 `--baseline` 可用同一个观测器运行原版 02、03、08。原版 05 的人工启动及任务调用日志另行记录。

- PD+ 比较参考/实测关节角、速度，以及 `Control.feedforward` 和估计状态中记录的 effort。原版没有参考话题，由满幅余弦和首个控制样本近似重建参考零相位。Lite 使用带时间戳的原始参考消息。
- MPC 用 `MpcDebug.trajectory_point_id` 关联输入，记录实际状态与关节参考的误差、预测节点数、求解硬件墙钟耗时、CSQP 迭代和 KKT 范数。默认参考是在笛卡尔空间的加权正弦。
- 抓放记录相机来源的物体位姿、是否生成 HPP 计划、夹爪接触反馈和任务状态。只用 Gazebo 真值评价物体位姿误差、是否离开支撑面及最终是否位于目标箱中。用于评价的真值发布到独立话题。
- 避障以与 MPC 相同的 Pinocchio/Coal 模型，从真实关节状态及预测状态分别计算手部胶囊到障碍物胶囊的最小距离。记录低于 0.01 m 的采样数、笛卡尔跟踪误差、求解时间和 KKT 范数。预测松弛量与实测接触分别记录。

## 运行证据

- [原版 02、03、08 运动与控制器基线](experiments/results/baseline/summary.json)。本地复跑的三个模式均有活动控制器、仿真钟和非零关节运动。
- [原版 05 任务日志](experiments/results/baseline/demo_05_task.log)。固定姿态消息进入了 HPP。原版规划入口即使传入关闭查看器选项，仍创建 Gepetto 客户端。本次原版任务停在 CORBA 查看器连接，未取得完整抓放数据。
- [真机接口模型核查](experiments/results/hardware-model.log)与[驱动源码构建](experiments/results/hardware-build.log)。Franka Panda 和 FR3 的真实、Gazebo 和 GenericSystem 模型均能展开，关节位置、速度、力矩接口及模型限制均有检查。锁定源码的 `franka_hardware` 和 `franka_gripper` 已编译。本次没有连接真机。
- [对比 JSON](experiments/results/comparison/)包含测量窗口、采样数和误差分量。原版固定模拟检测不是物理抓放基线，Lite 相机、标签、箱体和接触场景是为验证真实图像与刚体接触而加入的。

## 模型与资源差异

Lite 的 PD+、MPC 跟踪和在线避障沿用上游 Panda、实验参考与数值参数。控制器启动改成在广播器就绪后成组激活，并直接向 MPC 和参考节点提供相同的关节列表及 OCP 时间步。日志和图形进程会影响墙钟统计。

抓放的 Gazebo 场景使用 480 × 360 RGB 相机、15 Hz 图像、原版纸盒外形、两个固定箱体及独立动态纸盒。软件渲染配置只改图像开销。HPP 使用原约束图和路径验证。Gazebo 夹爪在抓放模式使用单独的接触力增益，真机继续通过 Franka 的 Grasp action。视觉 TF 保留最后一次有效检测应对手指遮挡。

HappyPose 的真实模型推理需要模型权重和支持的数据集。现场 RealSense 标定和真实机械臂实验仍需在实物环境验证。
