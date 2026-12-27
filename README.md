# AGIMUS Lite

同一套 Franka Panda 模型和实时 C++ 线性反馈控制器运行四个实验。控制与规划共用 AGIMUS 的 ROS 2 接口及原版 Pinocchio、Crocoddyl、mim_solvers、Coal、COLMPC 和 HPP。

| 模式 | 启动参数 | 实验参数 |
| --- | --- | --- |
| PD+ | `mode:=pd_plus` | [关节参考与增益](src/agimus_lite/config/pd_plus/pd_plus_controller_params.yaml) |
| MPC 跟踪 | `mode:=mpc` | [OCP](src/agimus_lite/config/mpc/ocp_definition_file.yaml)、[参考轨迹权重](src/agimus_lite/config/mpc/trajectory_weights.yaml) |
| 视觉抓放 | `mode:=pick_place` | [视觉伺服 OCP](src/agimus_lite/config/pick_place/ocp_definition_file.yaml)、[AprilTag](src/agimus_lite/config/pick_place/apriltag.yaml) |
| MPC 在线避障 | `mode:=collision_avoidance` | [距离约束](src/agimus_lite/config/collision_avoidance/ocp_definition_file.yaml)、[目标及权重](src/agimus_lite/config/collision_avoidance/goal_publisher_params.yaml)、[障碍物](src/agimus_lite/config/collision_avoidance/obstacle.yaml) |

[架构与数据流](ARCHITECTURE.md) · [原版源码映射](UPSTREAM_MAPPING.md) · [实验方法和结果](EXPERIMENTS.md)

## 复用已有 Humble 容器

当前 VM 的 `agimus-dev` 已具备 AprilTag 和 HPP bin-picking。下面的命令把 Lite 源码同步到容器内的独立路径 `/home/gepetto/agimus_lite`。

```bash
export AGIMUS_LITE_REUSE_CONTAINER=agimus-dev
./agimus-lite build
./agimus-lite launch mode:=pd_plus
./agimus-lite launch mode:=mpc
./agimus-lite launch mode:=pick_place
./agimus-lite launch mode:=collision_avoidance
```

一次运行一个模式。加载 Humble、依赖空间和 Lite 安装空间后也可以直接执行 `ros2 launch agimus_lite bringup.launch.py mode:=mpc`。通过 `./agimus-lite launch --show-args` 查看全部启动参数。

抓放启动后，从第二个终端发出任务请求。默认物体是带 AprilTag 的 `tless/obj_31` 纸盒，RGB 图像和内参来自 Gazebo 相机。

```bash
export AGIMUS_LITE_REUSE_CONTAINER=agimus-dev
./agimus-lite exec ros2 service call /agimus_lite/pick_place/start std_srvs/srv/Trigger '{}'
./agimus-lite exec ros2 topic echo /agimus_lite/pick_place/status --qos-durability transient_local
```

- `vision_type:=apriltag_det` 使用图像检测。真机分支支持 RealSense 和图像校正。使用已有相机时设 `camera_driver:=external`。
- `vision_type:=happypose` 接收 `/happypose/detections`。安装 HappyPose ROS 和模型后，可用 `happypose_config:=/绝对路径/happypose.yaml` 启动检测器。仓库中的配置沿用上游 CUDA 参数，CPU 环境可选择 `device: cpu` 和较少的渲染线程。真实推理需要模型数据集对应的物体。Gazebo 默认纸盒场景专用于 AprilTag。
- `simulate_apriltag_det` 和 `simulate_happypose` 保留固定姿态对照，分别经过 TF 和检测消息接口。可用 `plan_only:=true` 运行 HPP 规划检查。真实图像仿真的托盘释放高度由 `release_height` 配置。
- `gz_headless:=true use_rviz:=false` 关闭 GUI，保留 Gazebo 物理和原控制频率。抓放的相机仍需要 OpenGL，当前 VM 默认软件渲染。BLAS 与 OpenMP 各使用一个线程。
- `controller_config`、`ocp_config`、`task_config` 和 `lfc_config` 接收对应 YAML 的绝对路径。`record_bag:=/路径/新目录` 保存 ROS 话题。PD+ 在 `/pd_plus/reference` 发布带时间戳的位置和速度参考。
- 运行中可用 `ros2 param set /obstacle_pose_publisher_node position '[0.5, 0.02, 0.22]'` 改变避障障碍物的位置。在 OCP YAML 的运行和终端节点处设置 `collision.constraint.lower`，默认 0.01 m。

## 独立安装

```bash
unset AGIMUS_LITE_REUSE_CONTAINER
./agimus-lite image
./agimus-lite build
./agimus-lite launch mode:=mpc gz_headless:=true use_rviz:=false
```

独立镜像复用锁定的 Humble ABI，并增加 AprilTag、图像校正、NumPy 和 HPP bin-picking。在独立容器中，本目录挂载为 `/work/agimus_lite`。

```bash
./dependencies/fetch-sources agimus_controller linear-feedback-controller franka_description
```

省略名称可获取 [锁定表](dependencies/sources.tsv) 中全部审查源码。可在独立容器中重建 AGIMUS 数值控制包，在实验前加载源码 overlay：

```bash
./agimus-lite exec colcon build --base-paths dependencies/sources/agimus_controller \
  --packages-select agimus_controller agimus_controller_ros \
  --build-base .cache/controller-build --install-base .cache/controller-install \
  --executor sequential
./agimus-lite exec bash -c 'source .cache/controller-install/local_setup.bash; ros2 launch agimus_lite bringup.launch.py mode:=mpc'
```

替换 Pinocchio、Coal、Crocoddyl 或 HPP 的 ABI 时，应一起重建相关绑定和依赖包。

## 真机

默认使用仿真。操作员准备好机器人与现场后，可显式传入 `backend:=hardware confirm_hardware:=true robot_ip:=<FCI IPv4>`。Franka Emika Panda 默认 `arm_id:=fer`。FR3 使用 `arm_id:=fr3` 以及与机器人固件匹配的 libfranka。真机启动在激活力矩控制器前应用原版默认碰撞阈值。实际验证范围见 [EXPERIMENTS.md](EXPERIMENTS.md)。
