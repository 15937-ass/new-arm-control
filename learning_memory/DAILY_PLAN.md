# 机器人项目逐日学习计划

2027 年 1 月 2 日至 2 月 4 日，共 29 个学习日。周日休息，2 月 5 日机动。每天一个主题，学到当日终点即可。Modern Robotics 自主顺读，不计入项目进度。

**使用方法**　导师先读[教学协议](README.md)、[实际断点](STATE.md)和[知识记录](KNOWLEDGE.md)，按下表对应编号开课。日期用于安排节奏，断点决定实际起点。表中链接供导师备课和定位，学生无需筛选源码、打卡或写日志。

- 机械臂沿用 AGIMUS Lite 的仿真与同一组跟踪记录，保留必要的计算核对。避障与抓放只学新增环节。
- 人形使用[第三方复现版](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/releases/tag/v1.1)的 e24 配套动作做 CPU 仿真。沿用同一段动作和一份推理程序。[官方仓库](https://github.com/HybridRobotics/supermimic)用于学习训练原理，不要求从零训练或真机部署。
- 原运行数据够用时直接复用。需要验证具体计算时再做对照，不安排批量扫参、独立简化模型或填充式实验。

## AGIMUS Lite · 从测量到关节力矩

| 单元 | 计划日 | 今天做什么 | 学到哪里 | 入口 |
|---|---|---|---|---|
| D01 | 01-02 | 追踪一帧关节测量，读懂订阅注册、回调函数和执行器的关系。 | 能说清为什么注册时传入 `self.sensor_callback`，消息到达后由谁调用它。 | [pd_plus.py 88–97](https://github.com/15937-ass/new-arm-control/blob/cff2da66e0dcf00c141c8c24663a9fd61320b5cd/src/agimus_lite/agimus_lite/controllers/pd_plus.py#L88-L97) |
| D02 | 01-04 | 沿前两帧传感器消息，区分轨迹初值和持续更新的测量值。 | 能解释 q0、t0_sensor、q_m、dq_m 各在何时改变。 | [pd_plus.py 184–192](https://github.com/15937-ass/new-arm-control/blob/cff2da66e0dcf00c141c8c24663a9fd61320b5cd/src/agimus_lite/agimus_lite/controllers/pd_plus.py#L184-L192) |
| D03 | 01-05 | 从重力计算需要的物理参数，追到 URDF、关节顺序和 Pinocchio 模型。 | 能解释 Model 与 Data 的分工，以及控制器何时具备计算条件。 | [pd_plus.py 164–180](https://github.com/15937-ass/new-arm-control/blob/cff2da66e0dcf00c141c8c24663a9fd61320b5cd/src/agimus_lite/agimus_lite/controllers/pd_plus.py#L164-L180) |
| D04 | 01-06 | 从运动要求推导余弦轨迹，在同一份 Python 文件中写出参考函数。 | 给定初始角、幅值、周期与时刻，函数能返回相互一致的位置和速度。 | [pd_plus.py 124–133](https://github.com/15937-ass/new-arm-control/blob/cff2da66e0dcf00c141c8c24663a9fd61320b5cd/src/agimus_lite/agimus_lite/controllers/pd_plus.py#L124-L133) |
| D05 | 01-07 | 在参考函数旁实现 PD+ 力矩计算，合成重力项与两项反馈。 | 用原运行中一帧非初始数据核对力矩，能说明误差符号和向量形状。 | [pd_plus.py 207–219](https://github.com/15937-ass/new-arm-control/blob/cff2da66e0dcf00c141c8c24663a9fd61320b5cd/src/agimus_lite/agimus_lite/controllers/pd_plus.py#L207-L219) |
| D06 | 01-08 | 读懂 Control 消息如何装入力矩、反馈增益和初始状态。 | 能区分控制消息与参考消息，并说明 feedforward 字段已经包含哪些反馈。 | [pd_plus.py 238–248](https://github.com/15937-ass/new-arm-control/blob/cff2da66e0dcf00c141c8c24663a9fd61320b5cd/src/agimus_lite/agimus_lite/controllers/pd_plus.py#L238-L248) |
| D07 | 01-09 | 跟踪底层 C++ 控制器用最新测量修正力矩的过程。 | 能解释为什么相同的上层消息在两个控制周期可能产生不同的力矩。 | [lf_controller.cpp 51–57](https://github.com/loco-3d/linear-feedback-controller/blob/faed5c349f0685214e8db9e4a96b16349cd8edf9/src/lf_controller.cpp#L51-L57) |

## AGIMUS Lite · 预测控制、避障与抓放

| 单元 | 计划日 | 今天做什么 | 学到哪里 | 入口 |
|---|---|---|---|---|
| D08 | 01-11 | 从一次末端跟踪建立 MPC 的有限时域最优控制问题。 | 能写出初始状态、决策变量、动力学约束与目标，解释为什么只执行第一步。 | [AGIMUS Lite 架构说明](https://github.com/15937-ass/new-arm-control/blob/cff2da66e0dcf00c141c8c24663a9fd61320b5cd/ARCHITECTURE.md) |
| D09 | 01-12 | 把末端跟踪、关节姿态和力矩要求对应到代价配置。 | 能区分运行代价、终端代价与必须满足的约束。 | [ocp_definition_file.yaml 28–38](https://github.com/15937-ass/new-arm-control/blob/cff2da66e0dcf00c141c8c24663a9fd61320b5cd/src/agimus_lite/config/mpc/ocp_definition_file.yaml#L28-L38) |
| D10 | 01-13 | 沿 `MPC.run` 追踪参考窗口、上次解的复用和求解器调用。 | 能区分物理初始状态与求解初值，说明如何用旧解启动下一次求解。 | [mpc.py 38–55](https://github.com/agimus-project/agimus-controller/blob/c62ed3bab252ebfb08e72ca26df13dbcda4b358a/agimus_controller/agimus_controller/mpc.py#L38-L55) |
| D11 | 01-14 | 追踪预测序列如何选出第一步控制量并经 ROS 2 发布。 | 能指出 PD+ 和 MPC 从哪里共用底层控制器，解释两种增益各来自哪里。 | [mpc_node.py 415–423](https://github.com/15937-ass/new-arm-control/blob/cff2da66e0dcf00c141c8c24663a9fd61320b5cd/src/agimus_lite/agimus_lite/controllers/mpc_node.py#L415-L423) |
| D12 | 01-15 | 观察一次避障，把几何距离要求写成约束并对应配置。 | 能说明哪些物体要保持距离、约束放在哪些节点、为什么轨迹会偏离参考。 | [避障配置 50–59](https://github.com/15937-ass/new-arm-control/blob/cff2da66e0dcf00c141c8c24663a9fd61320b5cd/src/agimus_lite/config/collision_avoidance/ocp_definition_file.yaml#L50-L59) |
| D13 | 01-16 | 追踪一次视觉抓放中的目标位姿、路径规划、MPC 跟踪与夹爪动作。 | 能借一段演示解释各环节的衔接。若运行中断，定位最后成功的环节并记录阻塞。 | [orchestrator.py 508–523](https://github.com/15937-ass/new-arm-control/blob/cff2da66e0dcf00c141c8c24663a9fd61320b5cd/src/agimus_lite/agimus_lite/tasks/pick_place/orchestrator.py#L508-L523) |

## SuperMimic · G1 仿真与策略部署

| 单元 | 计划日 | 今天做什么 | 学到哪里 | 入口 |
|---|---|---|---|---|
| D14 | 01-18 | 选一段 G1 动作，用配套预训练策略在 MuJoCo 运行一次，保留后续要用的状态。 | 能对照这次运行区分参考动作、策略目标与仿真实际运动。 | [e24 发布包与文件说明](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/blob/f8f60d7bbdba68468c050ef100af02d752ca238e/docs/REAL_ROBOT_LEAN35KFS.md#L15-L32) |
| D15 | 01-19 | 借支撑与腾空两个瞬间理解浮动基座、接触力与关节驱动。 | 能解释为什么 29 个关节指令无法直接指定骨盆位姿。 | [sim2sim.py 696–709](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/blob/f8f60d7bbdba68468c050ef100af02d752ca238e/scripts/deploy/sim2sim.py#L696-L709) |
| D16 | 01-20 | 拆开单帧观测，在自己的推理程序中整理历史输入。 | 能从 930 个输入中追溯一项对应的物理量和时刻。 | [core.py 165–176](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/blob/f8f60d7bbdba68468c050ef100af02d752ca238e/src/supermimic/deploy/core.py#L165-L176) |
| D17 | 01-21 | 提取未来参考帧，结合历史观测调用 ONNX 策略。 | 能解释两组输入怎样产生 29 个动作，以及末帧附近如何保持输入长度。 | [core.py 178–181](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/blob/f8f60d7bbdba68468c050ef100af02d752ca238e/src/supermimic/deploy/core.py#L178-L181) |
| D18 | 01-22 | 由关节 PD 力矩限制反推目标角范围，补齐动作到目标角的转换。 | 能在程序里说明缩放、默认角与限幅怎样影响一个关节。 | [core.py 211–223](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/blob/f8f60d7bbdba68468c050ef100af02d752ca238e/src/supermimic/deploy/core.py#L211-L223) |
| D19 | 01-23 | 串起一次策略更新与随后的仿真步进。 | 能解释策略目标保持不变时，底层 PD 力矩为什么仍随测量变化。 | [sim2sim.py 655–675](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/blob/f8f60d7bbdba68468c050ef100af02d752ca238e/scripts/deploy/sim2sim.py#L655-L675) |

## SuperMimic · 官方训练方法

| 单元 | 计划日 | 今天做什么 | 学到哪里 | 入口 |
|---|---|---|---|---|
| D20 | 01-25 | 对照论文和官方训练循环，梳理采样、世界模型拟合和策略改进。 | 能区别世界模型和策略各自的输入、输出及更新信号。 | [论文图 2](https://arxiv.org/pdf/2610.28480v3#page=4) |
| D21 | 01-26 | 沿一段状态与动作序列追踪世界模型的多步预测。 | 能指出第二步从哪个状态出发，区分预测值和仿真监督目标。 | [wm_learner.py 160–167](https://github.com/HybridRobotics/supermimic/blob/9de62fb7f905fbe9510e0a18256cd39c945c66d5/src/supermimic/learners/wm_learner.py#L160-L167) |
| D22 | 01-27 | 从源码还原世界模型的分组预测损失。 | 能解释权重和分组宽度的作用，以及预测准确与跟踪质量的区别。 | [wm_learner.py 178–191](https://github.com/HybridRobotics/supermimic/blob/9de62fb7f905fbe9510e0a18256cd39c945c66d5/src/supermimic/learners/wm_learner.py#L178-L191) |
| D23 | 01-28 | 用同一段落地动作理解跟踪奖励、动作变化和关节越界惩罚。 | 能解释只看关节角误差会漏掉哪些问题，并从单步奖励讲到整段回报。 | [tracking_reward.py 78–92](https://github.com/HybridRobotics/supermimic/blob/9de62fb7f905fbe9510e0a18256cd39c945c66d5/src/supermimic/utils/tracking_reward.py#L78-L92) |
| D24 | 01-29 | 用两步预测推导未来奖励如何沿世界模型影响当前策略。 | 能沿链式法则说明固定模型参数后为何依然能对动作求导。 | [policy_learner.py 89–104](https://github.com/HybridRobotics/supermimic/blob/9de62fb7f905fbe9510e0a18256cd39c945c66d5/src/supermimic/learners/policy_learner.py#L89-L104) |
| D25 | 01-30 | 理解有限预测结束后如何用 Critic 估计后续价值。 | 能区分预测截断与任务终止，并比较策略训练和 MPC 各在何时优化什么。 | [policy_learner.py 149–155](https://github.com/HybridRobotics/supermimic/blob/9de62fb7f905fbe9510e0a18256cd39c945c66d5/src/supermimic/learners/policy_learner.py#L149-L155) |

## G1 推理复现与项目整理

| 单元 | 计划日 | 今天做什么 | 学到哪里 | 入口 |
|---|---|---|---|---|
| D26 | 02-01 | 接通自己的观测、目标、策略推理与动作转换程序。 | 用同一输入核对原版和自写程序的一帧目标角，有差异就定位首次分歧。 | [core.py 191–209](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/blob/f8f60d7bbdba68468c050ef100af02d752ca238e/src/supermimic/deploy/core.py#L191-L209) |
| D27 | 02-02 | 用已有仿真状态录制一段 G1 演示，从参考帧讲到实际运动。 | 能讲清控制闭环，区分自己的实现、复用的策略和读过的训练方法。 | [sim2sim.py 726–742](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/blob/f8f60d7bbdba68468c050ef100af02d752ca238e/scripts/deploy/sim2sim.py#L726-L742) |
| D28 | 02-03 | 整理两个项目的运行入口、依赖、个人实现和演示。 | 每个项目有一份可按步骤复现的说明，标出已验证的范围。 | 已有代码、日志与演示 |
| D29 | 02-04 | 把两个项目整理成实习简历条目，练习讲解核心算法。 | 每项技术描述都能找到对应的代码、演示或实测证据。 | 项目说明与岗位要求 |
