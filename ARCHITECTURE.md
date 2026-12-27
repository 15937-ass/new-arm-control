# 架构与数据流

Lite 的 colcon 工作区只有一个 ROS 2 包。上游消息、实时控制插件和第三方数值库由 Humble underlay 提供。

```text
src/agimus_lite/
├── launch/bringup.launch.py
├── agimus_lite/
│   ├── bringup/                模型、后端、模式启动与 RViz 轨迹
│   ├── controllers/pd_plus.py  PD+ 关节参考与重力补偿
│   ├── planning/               HPP CORBA、规划图与路径采样
│   ├── perception/            AprilTag / HappyPose 与 TF
│   └── tasks/                 抓放流程、避障目标及障碍物
├── config/                    机器人和实验参数
├── models/                    HPP、MPC 与 Gazebo 场景
└── visualization/             RViz 配置
dependencies/                  容器启动与上游源码锁
experiments/                   验证脚本、测量和结果
```

```mermaid
flowchart LR
    Gazebo["Gazebo 物理 / clock"] --> CM["ros2_control"]
    FCI["libfranka / franka_hardware"] --> CM
    CM --> LFC["C++ 线性反馈 1 kHz"]
    LFC -->|"Sensor: q, dq, effort"| Ctrl["PD+ 或 AGIMUS MPC"]
    Ctrl -->|"Control: u_ff, K, x0"| LFC
    LFC -->|"关节力矩"| CM
    Ctrl -->|"mpc_debug"| RViz
    CM -->|"joint_states + TF"| RViz
    Camera["Gazebo RGB / RealSense"] --> Vision["AprilTag / HappyPose"]
    Vision -->|"物体位姿"| HPP["HPP 约束图与路径"]
    HPP -->|"mpc_input"| Ctrl
    Vision -->|"support_link → current_object"| Ctrl
    HPP -->|"gripper action"| CM
    Obs["障碍物 Pose / TF"] --> Ctrl
```

`bringup.launch.py` 组装 ROS actions。机器人模块渲染共享的 Franka xacro，发布常规 URDF、Pinocchio 碰撞 URDF 和 SRDF。Gazebo 后端先生成机器人并激活广播器和夹爪，再成组激活 LFC 与状态估计器。FCI 后端应用默认碰撞阈值，再激活力矩控制器。上层实验节点在控制器激活后启动。

- **PD+** 从 `/sensor` 获取测量，参考采用余弦位移和速度导数。控制律为 `τ = g(q) − Kp(q − qᵣ) − Kd(dq − dqᵣ)`。节点发布前馈、增益与线性化初态，C++ 插件按上游参数执行实时反馈和重力项处理。
- **MPC** 的状态为 `[q, dq]`，输入为关节力矩。正向动力学满足 `M(q)·ddq + h(q,dq) = τ`，Crocoddyl 通过 Pinocchio 计算加速度与导数，并用 Euler 积分连接 shooting 节点。各模式 YAML 决定状态、力矩、末端姿态或视觉残差的权重，并指定动态避障约束。原版 `MPC.run` 更新窗口和热启动，mim_solvers 的 `SolverCSQP` 求解。ROS 节点发布第一步前馈力矩及反馈矩阵，C++ LFC 执行 `τ_ff + K·(x₀ − x)`，配置启用原版重力项处理。
- **抓放** 的 HPP 约束图组织空载、预抓、抓取、搬运和放置。HPP 验证碰撞并生成带时间参数的路径。任务采样 `q, dq, ddq` 后调用原版视觉伺服参考生成器，接近阶段启用视觉残差。手爪遮挡标签时延用相机最后观测的静止目标位姿。夹爪通过 ROS action 执行，Gazebo 纸盒是独立刚体。
- **在线避障** 在运行和终端节点用 COLMPC 的 `ResidualDistanceCollision2` 约束手部胶囊到障碍物胶囊的距离。COLMPC 提供导数，Coal 提供几何计算，CSQP 联合优化整个窗口。障碍物 Pose 进入 MPC，RViz 显示实际、预测和参考轨迹。

| 依赖职责 | 实际调用 |
| --- | --- |
| 动力学与最优控制 | Pinocchio、EigenPy、Crocoddyl、mim_solvers、ProxSuite、AGIMUS Controller |
| 实时执行 | linear-feedback-controller、ROS 消息、ros2_control、controller_manager |
| 几何与规划 | Coal、COLMPC、HPP core/manipulation、CORBA、bin-picking |
| 真机 | Franka xacro、franka_hardware、franka_gripper、libfranka |
| 仿真和显示 | Gazebo Fortress、Franka Ignition ros2_control、ros_gz、robot_state_publisher、RViz |
| 感知 | Gazebo/RealSense 相机、image_proc、apriltag_ros；HappyPose ROS 和模型按需加载 |

固定镜像仍包含上游其他软件包。Tiago Pro、远程部署、多机器人、OLT 多级跟踪和扩散热启动未进入四个模式的 Lite 启动图。
