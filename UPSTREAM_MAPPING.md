# 上游源码映射

原版 `agimus-demos` 为 `humble-devel` 的 `5586a0ec98a3a90665e713677d2435a737debad5`。相关的本地变更包括 Demo 05 启动脚本的可执行权限及 Franka RViz 配置。

下表 Lite 路径相对于 `src/agimus_lite/`。

| 原版入口 | Lite 中的位置 |
| --- | --- |
| `agimus_demo_02_simple_pd_plus/config/` | `config/pd_plus/` |
| `linear-feedback-controller/tests/pd_plus_controller.py` | `agimus_lite/controllers/pd_plus.py`，增加关节参考发布 |
| `linear-feedback-controller/src/{linear_feedback_controller_ros,linear_feedback_controller,lf_controller}.cpp` | 原版实时插件，源码在 `dependencies/sources/linear-feedback-controller/` |
| `agimus_demo_03_mpc_dummy_traj/{config,urdf}/` | `config/mpc/`、`models/mpc/` |
| `agimus_controller_ros/agimus_controller_ros/agimus_controller.py` | `agimus_lite/controllers/mpc_node.py`，关节列表由统一启动入口注入 |
| `agimus_controller_ros/agimus_controller_ros/simple_trajectory_publisher.py` | `agimus_lite/controllers/trajectory_publisher.py`，共享关节列表和 OCP 时间步 |
| `agimus_controller/agimus_controller/{mpc.py,ocp_base_croco.py,ocp/ocp_croco_generic.py}` | 原版滚动 MPC、CSQP 与 OCP 定义，源码在 `dependencies/sources/agimus_controller/` |
| `agimus_demo_05_pick_and_place` 中的 `orchestrator.py`、`franka_gripper_client.py`、`async_subscriber.py` | `agimus_lite/tasks/pick_place/` |
| Demo 05 的 `hpp_client.py`、`bin_picking.py`、`create_graph.py`、`utils.py`、`corba.py` | `agimus_lite/planning/` |
| Demo 05 的 `config/`、`urdf/`、`srdf/` | `config/pick_place/`、`models/pick_place/` |
| `agimus_demos_common` 的 `happypose_simulation.py`、`happypose_to_tf_node.py` | `agimus_lite/perception/` |
| `olt_ros2_pipeline` 的 `apriltag_tf_to_world.py`、`realsense_apriltag.launch.py` | `agimus_lite/perception/apriltag_pose.py`、`agimus_lite/bringup/experiments.py` |
| `olt_ros2_pipeline/config/happypose_config.yaml` | `config/pick_place/happypose.yaml` |
| `agimus_demo_08_collision_avoidance/` 的目标、障碍物、OCP 与 RViz | `agimus_lite/tasks/`、`config/collision_avoidance/`、`visualization/collision_avoidance.rviz` |
| `colmpc/include/colmpc/residual-distance-collision-2.hxx` | 原版几何残差和梯度，由 Mode 4 OCP 调用 |
| `agimus_demos_common/launch/franka/franka_*.launch.py` | `launch/bringup.launch.py`、`agimus_lite/bringup/robot.py` |
| `franka_description/robots/{fer,fr3,common}/` 与 `franka_ros2/franka_{hardware,gripper,ign_ros2_control}/` | 原版 xacro、FCI 驱动、夹爪与 Gazebo 系统插件 |

## 安装版本核对

通过 Docker 镜像摘要、构建历史和安装空间的 package.xml 核对版本。主机运行 Jazzy，实验容器运行 Humble。容器实际使用 Pinocchio 4.0.0、Crocoddyl 3.2.1、Coal 3.0.2、COLMPC 0.4.0、mim_solvers 0.2.0 及 HPP 8.0.0。原版清单中的部分版本早于实际依赖。

安装空间的 MPC ROS 入口、PD+ 脚本及 Franka 共用 xacro 与锁定源码逐文件一致。HPP bin-picking 使用对应提交和 HPP 8 的 `joint.hh` 兼容补丁。本地源码入口与完整提交见 [sources.tsv](dependencies/sources.tsv)。源码和视觉资源随附上游许可。
