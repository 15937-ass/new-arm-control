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

## 原版与 Lite 定量对比

| 模式和指标 | 原版 | Lite |
| --- | ---: | ---: |
| PD+ 关节角误差 RMS，rad | 0.02351 | 0.02485 |
| PD+ 关节速度误差 RMS，rad/s | 0.03739 | 0.03785 |
| PD+ 前馈力矩 RMS，N·m | 9.347 | 9.036 |
| MPC 末端平移误差 RMS，mm | 16.68 | 16.67 |
| MPC 求解耗时 P95，ms | 62.74 | 123.80 |
| MPC KKT 范数 P95 | 3.01 × 10⁻⁵ | 5.26 × 10⁻⁵ |
| 避障末端平移误差 RMS，m | 0.1190 | 0.1441 |
| 避障实测最小间距，mm | 13.902 | 9.982 |
| 避障实测低于 10 mm 的采样数 | 0 / 359 | 1 / 377 |
| 避障预测最小间距，mm | 9.986 | 9.980 |
| 避障预测低于 10 mm 的窗口数 | 1 / 687 | 4 / 766 |
| 避障求解耗时 P95，ms | 81.92 | 31.38 |

Lite 的避障实测最小间距较 10 mm 下界低约 18 µm。结果按原值记录。实际运动距离取决于控制和跟踪误差，预测距离也受求解容差影响。两套系统的执行顺序和 VM 并行负载有差异，墙钟耗时可作为本次运行记录。

## AprilTag 物理抓放

[通过的完整任务](experiments/results/pick_place/physical_trial.json)使用 Gazebo RGB 图像与内参、AprilTag、HPP、原版视觉伺服 MPC 和 ros2_control 夹爪。纸盒被提离源箱，完成搬运、张爪和撤离，最终留在目标箱内。[阶段日志](experiments/results/pick_place/physical_run.log)

| 本次观测 | 数据 |
| --- | --- |
| 定位误差 RMS | 5.23 mm，0.113° |
| HPP 规划时长 | 1.19 s 仿真时间 |
| 接触后测得手指开口 | 40.2 mm |
| 纸盒标签最高点 | 0.559 m |
| 纸盒标签最终位置（世界坐标） | (0.376, −0.108, 0.046) m |
| 从任务就绪至流程结束 | 40.53 s 仿真时间 |
| MPC 预测节点数与求解耗时 P95 | 20 节点，71.25 ms |

在独立容器用同一默认参数复跑了[第二次物理抓放](experiments/results/pick_place/standalone_physical_pick_place.json)。两次最终验证均成功规划、抓取和放置。第二次纸盒标签最高点为 0.561 m，最终在世界坐标 (0.426, −0.192, 0.046) m，任务从就绪到完成经历 36.67 s 仿真时间。样本为两次最终配置试验。[第二次阶段日志](experiments/results/pick_place/standalone_physical_run.log)

[调试记录](experiments/results/pick_place/)保留夹爪增益不足和末端判定超时的试验。独立对比中，原版 Demo 05 的固定模拟感知没有提供可对比的物理成功率。

## 模型与资源差异

Lite 的 PD+、MPC 跟踪和在线避障沿用上游 Panda、实验参考与数值参数。控制器启动改成在广播器就绪后成组激活，并直接向 MPC 和参考节点提供相同的关节列表及 OCP 时间步。日志和图形进程会影响墙钟统计。

抓放的 Gazebo 场景使用 480 × 360 RGB 相机、15 Hz 图像、原版纸盒外形、两个固定箱体及独立动态纸盒。软件渲染配置只改图像开销。HPP 使用原约束图和路径验证。Gazebo 夹爪在抓放模式使用单独的接触力增益，真机继续通过 Franka 的 Grasp action。视觉 TF 保留最后一次有效检测应对手指遮挡。

HappyPose 的真实模型推理需要模型权重和支持的数据集。现场 RealSense 标定和真实机械臂实验仍需在实物环境验证。

## 图形与扰动检查

- 打开 Gazebo 和 RViz 运行 MPC，记录 6 s 仿真、31 个预测节点及 29 次轨迹标记更新。标记同时包含参考、预测和实测三条曲线。[测量](experiments/results/integration/lite_graphical_mpc.json) · [图形进程日志](experiments/results/integration/graphical.log)
- 向 Gazebo 的 Panda 手部施加 5 N 侧向脉冲，仿真时钟持续约 0.53 s。14 s 窗口内持续求解，实测最小距离 43.0 mm。该试验验证扰动入口及控制链。[测量](experiments/results/integration/lite_disturbance.json)

```bash
./agimus-lite verify collision_avoidance --disturbance --sim-seconds 14 \
  --output experiments/runs/disturbance.json
./agimus-lite verify mpc --sim-seconds 6 --require-visualization \
  --launch-arg use_rviz:=true --launch-arg gz_headless:=false \
  --output experiments/runs/graphical-mpc.json
```


## 独立容器

从镜像摘要重新构建了 Lite 镜像，HPP bin-picking 与 HPP 8 兼容补丁随镜像编译。新容器通过 colcon 构建，能够导入 Pinocchio、Coal、COLMPC、Crocoddyl、mim_solvers 和本地 HPP 应用层。独立容器使用 Lite 的挂载路径与安装空间运行 Gazebo，四个模式均通过对应验证。PD+ 跟踪完成 8 s 仿真窗口，MPC 跟踪完成 10 s，在线避障完成 45 s，AprilTag 抓放完成了完整任务。两个固定姿态感知分支也均成功生成 HPP 计划。

[PD+](experiments/results/integration/standalone_pd_plus.json) · [MPC](experiments/results/integration/standalone_mpc.json) · [在线避障](experiments/results/integration/standalone_collision_avoidance.json) · [物理抓放](experiments/results/pick_place/standalone_physical_pick_place.json) · [模拟 AprilTag](experiments/results/integration/standalone_sim_apriltag.json) · [模拟 HappyPose](experiments/results/integration/standalone_sim_happypose.json)

独立容器串行运行 Gazebo 和 RViz 时也发布了三条轨迹。MPC 参考轨迹按求解器的非均匀时间步选取节点。[图形复测](experiments/results/integration/standalone_graphical_mpc.json)

在同一镜像内从锁定源码重建了 `agimus_controller` 和 `agimus_controller_ros`。加载源码 overlay 后，Python 从其中导入了 `agimus_controller.mpc`。
