# 机器人项目逐日学习计划

2027 年 1 月 2 日至 2 月 4 日，共 29 个学习日。周日休息，2 月 5 日机动。每天约 4.5 小时项目学习，自主顺读《Modern Robotics》另计。

**先看 [当前断点](STATE.md)，再查对应行。** 日期用于调配精力。每行是一组课，表中的步骤可以分多轮展开，每轮围绕一个问题安排约 15–20 分钟的阅读、推理与查证。导师按[教学协议](README.md)备课，不把整行内容一次发完，也不要求学生挨个打开链接。D01 保留历史，从 D02 起使用调整后的安排。

- 机械臂课程涉及通信、模型、参数或启动时，按 [ROS 2 主教材索引](#ros-2) 选读，再对照当日项目依据。
- 先沿原项目的一次运动推进，有现成代码、输出或日志就直接复用。版本、配置与统计口径由导师核实。每个链接都是备课入口，跨文件的部分分轮处理。
- 比预计快时，先解释本行证据中的一个实际差异，再接下一行最相邻的问题。若问题已清楚可直接接下去。比预计慢时停在最近的完整结论，未完成部分顺延。学生无需选择下一项。
- 保留原定的参考与力矩计算、G1 推理复现和两份演示。新代码只服务原项目。已有汇总结果可供分析，单帧复算须有同一次运行中对齐的原始量。若缺失，标明未验证，不用合成帧冒充实测。

## 一　AGIMUS Lite · 从关节测量到力矩

只用仿真。沿 [机械臂数据流](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/ARCHITECTURE.md#L21-L41) 区分 Lite、ROS 2 Humble 与[锁定的上游依赖](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/dependencies/sources.tsv#L1-L4)。D02 把 D01 未验证的通信问题与前两帧测量连起来。D04 把参考轨迹接到力矩计算，D05–D06 留给上下层接口和 C++ 反馈。有合适的机械臂运行记录时就保留作演示，后续无需为每项知识重新跑一遍。

| 计划日 | 当天要解释的问题 | 分几步讲清 | 项目依据与收束 |
|---|---|---|---|
| D01 · 01-02 | 这帧测量怎样进入 Python？ | 从 PD+ 跟踪任务辨认传感器和控制量。分开讲创建发布器、登记订阅、绑定方法、执行器调度。 | 已按旧计划讲至 [发布与订阅](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/src/agimus_lite/agimus_lite/controllers/pd_plus.py#L79-L97)。仅讲解，未确认掌握。实际记录的解释放在 D02 开头。 |
| D02 · 01-04 | 哪一帧会参与下一次控制？ | 先辨认三种统计量的来源，再沿一帧消息追到 Python。用两帧跟踪数组绑定、初始时刻与最新测量，最后插入一次定时器事件。 | [逐轮备课](lessons/D02.md) · [测量回调](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/src/agimus_lite/agimus_lite/controllers/pd_plus.py#L184-L192)。说明传感器样本数与控制样本数为何可以不同，指出汇总数据无法还原的时序。 |
| D03 · 01-05 | 有了七个关节角，为何还要等模型？ | 从重力项反推质量、质心和关节轴。追踪 URDF 消息、锁定关节、Model 与 Data，按关节名核对构型索引。 | 用 [建模回调](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/src/agimus_lite/agimus_lite/controllers/pd_plus.py#L164-L180) 和 [构型映射](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/src/agimus_lite/agimus_lite/controllers/pd_plus.py#L142-L162) 解释一个关节的存储位置、`nq` 与 `nv` 及模型迟到时的行为。 |
| D04 · 01-06 | 一条余弦参考怎样变成反馈力矩？ | 从初始姿态和零初速推导位置、速度。读参数、周期保护和逐元素运算。在原定的同一份代码里实现参考与力矩函数，从一个关节推进到七轴。 | 用 [幅值和周期](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/src/agimus_lite/config/pd_plus/pd_plus_controller_params.yaml#L12-L16) 检查 [参考函数](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/src/agimus_lite/agimus_lite/controllers/pd_plus.py#L124-L133) 的起点与半周期，再由 [力矩表达式](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/src/agimus_lite/agimus_lite/controllers/pd_plus.py#L207-L219) 检查正负号及数组形状。 |
| D05 · 01-07 | 上层发出的 Control 中装了什么？ | 核对上层力矩，再追到增益矩阵、初态与参考消息。对照消息定义，把同一份数据追到 C++ 回调，按需补引用、成员访问和最新消息的保存。 | 从 [封装](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/src/agimus_lite/agimus_lite/controllers/pd_plus.py#L221-L243)、[消息定义](https://github.com/loco-3d/linear-feedback-controller-msgs/blob/ef4bd47bd70fb20a012b5cac8bbb3a0d8a63e264/msg/Control.msg#L18-L27) 和 [接收端](https://github.com/loco-3d/linear-feedback-controller/blob/faed5c349f0685214e8db9e4a96b16349cd8edf9/src/linear_feedback_controller_ros.cpp#L625-L631) 找出实测速度与消息初态速度的差异。只有同步原始帧才做逐项数值比对。 |
| D06 · 01-08 | 同一条 Control 为什么可能产生不同力矩？ | 由一个控制周期引入 C++ 的 `const`、引用、指针和 Eigen 分块。区分两次测量，推导局部状态差与反馈。再看启动切换、重力处理和写入接口的最终值。 | 分别追踪 [反馈核心](https://github.com/loco-3d/linear-feedback-controller/blob/faed5c349f0685214e8db9e4a96b16349cd8edf9/src/lf_controller.cpp#L44-L59)、[切换逻辑](https://github.com/loco-3d/linear-feedback-controller/blob/faed5c349f0685214e8db9e4a96b16349cd8edf9/src/linear_feedback_controller.cpp#L133-L163) 与 [命令接口](https://github.com/loco-3d/linear-feedback-controller/blob/faed5c349f0685214e8db9e4a96b16349cd8edf9/src/linear_feedback_controller_ros.cpp#L205-L231)。解释何时能把反馈结果当作关节指令，并回看 [跟踪记录](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/experiments/results/comparison/lite_pd_plus.json#L42-L49)。 |

## 二　AGIMUS Lite · 预测控制、避障与视觉抓放

D07–D10 解决同一个末端跟踪问题，依次讲模型、优化目标、求解、执行。避障只展开新增约束。抓放分两天，先把物体定位到正确的坐标系，再沿实际日志看计划如何执行。

| 计划日 | 当天要解释的问题 | 分几步讲清 | 项目依据与收束 |
|---|---|---|---|
| D07 · 01-09 | 末端跟踪为什么要向前预测？ | 从一次仿真中的末端误差出发，建立状态、控制量和离散动力学。先推一个时间步，再把初始状态和状态转移串成有限预测窗口。 | 用 [时域配置](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/src/agimus_lite/config/mpc/agimus_controller_params.yaml#L4-L10) 和 [历史记录](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/experiments/results/comparison/lite_mpc.json#L13-L18) 解释 30 个控制区间与 31 个状态节点，检查变步长对预测时间的影响。 |
| D08 · 01-11 | 多条可行轨迹中，为什么选这一条？ | 从位姿误差构造残差，再加入关节和力矩代价。区分运行代价、终端代价与硬约束。推导有限时域问题，说明滚动执行和稳定性结论所需条件。 | 把目标逐项对应到 [运行模型](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/src/agimus_lite/config/mpc/ocp_definition_file.yaml#L2-L38)、[终端模型](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/src/agimus_lite/config/mpc/ocp_definition_file.yaml#L61-L80) 和 [轨迹权重](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/src/agimus_lite/config/mpc/trajectory_weights.yaml#L18-L32)。区分配置初值、运行更新和被注释的项。 |
| D09 · 01-12 | 下一轮优化怎样利用上次的解？ | 从参考缓冲区取出预测窗口。区分测量初态与数值初猜。沿一次旧解移位，解释局部近似、约束二次子问题、迭代与停止条件。 | 把 [MPC.run](https://github.com/agimus-project/agimus-controller/blob/c62ed3bab252ebfb08e72ca26df13dbcda4b358a/agimus_controller/agimus_controller/mpc.py#L37-L55)、[初猜](https://github.com/agimus-project/agimus-controller/blob/c62ed3bab252ebfb08e72ca26df13dbcda4b358a/agimus_controller/agimus_controller/warm_start_shift_previous_solution.py#L64-L83) 和 [求解入口](https://github.com/agimus-project/agimus-controller/blob/c62ed3bab252ebfb08e72ca26df13dbcda4b358a/agimus_controller/agimus_controller/ocp_base_croco.py#L159-L179) 分轮讲。结合 [迭代与残差](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/experiments/results/comparison/lite_mpc.json#L53-L69) 判断能证明的求解质量。 |
| D10 · 01-13 | 一串预测怎样变成当前周期的力矩？ | 连接传感器、参考和求解结果。找出第一个控制量和增益，追到共用的底层控制。用计算时间与跟踪误差检查实际表现。 | 对照 [发送函数](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/src/agimus_lite/agimus_lite/controllers/mpc_node.py#L415-L423)、[调用分支](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/src/agimus_lite/agimus_lite/controllers/mpc_node.py#L521-L537) 与 [求解计时](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/experiments/results/comparison/lite_mpc.json#L15-L25)。区分仿真时间、墙钟耗时和配置频率。 |
| D11 · 01-14 | 设置了 10 mm 间距，实测为什么可能更小？ | 沿避障记录确定几何体、距离和单位，建立不等式。定位运行和终端节点，分清预测最小值与实测采样，并讨论容差与采样间隔。 | 核对 [约束](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/src/agimus_lite/config/collision_avoidance/ocp_definition_file.yaml#L50-L59) 及 [实测距离](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/experiments/results/comparison/lite_collision_avoidance.json#L53-L62)、[预测距离](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/experiments/results/comparison/lite_collision_avoidance.json#L144-L153)。用各自分母报告低于阈值的次数，保留尚不能确定的原因。 |
| D12 · 01-15 | 相机看到的物体怎样成为抓取目标？ | 从一次抓放的检测记录进入，辨认相机、物体和机器人参考系。推导位姿变换方向，追踪 TF 查询、时间戳、失效条件与起止位姿。 | 用 [检测回调](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/src/agimus_lite/agimus_lite/perception/apriltag_pose.py#L19-L36)、[起点与目标](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/src/agimus_lite/agimus_lite/tasks/pick_place/orchestrator.py#L296-L330) 和 [位姿误差](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/experiments/results/pick_place/physical_trial.json#L20-L37) 解释一次检测何时能用于规划。 |
| D13 · 01-16 | 规划成功以后，怎样判断物体真的被放下？ | 沿同一次抓放逐段看 HPP 路径、MPC 跟踪、端点等待和夹爪动作。用手指开度和物体运动区分抓住、释放和放置成功。 | 用 [路径返回](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/src/agimus_lite/agimus_lite/tasks/pick_place/orchestrator.py#L508-L523)、[执行检查](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/src/agimus_lite/agimus_lite/tasks/pick_place/orchestrator.py#L528-L547) 对照 [事件日志](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/experiments/results/pick_place/physical_run.log#L1-L8) 和 [落箱记录](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/experiments/results/pick_place/physical_trial.json#L11-L15)。若运行中断，标出最后有证据的环节。 |

## 三　SuperMimic · G1 的 CPU 仿真与推理复现

部署沿用[第三方复现版 v1.1](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/releases/tag/v1.1) 的 e24 配套动作。沿同一份推理程序推进，D15 先讲单帧物理意义，D16 再处理历史数据。以 CPU、MuJoCo 与 ONNX 推理为限，不要求真机或从头训练。

| 计划日 | 当天要解释的问题 | 分几步讲清 | 项目依据与收束 |
|---|---|---|---|
| D14 · 01-18 | G1 怎样跟随一段给定动作？ | 从演示辨认参考、策略输出与实际运动。锁定 e24 配套策略、配置、动作和关节顺序。优先取得一段 CPU 仿真基线，后续复用同一条记录。 | 核对 [发布包](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/blob/f8f60d7bbdba68468c050ef100af02d752ca238e/docs/REAL_ROBOT_LEAN35KFS.md#L21-L28)、[仿真模式](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/blob/f8f60d7bbdba68468c050ef100af02d752ca238e/docs/SIM2SIM.md#L24-L34) 和 [运行结果字段](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/blob/f8f60d7bbdba68468c050ef100af02d752ca238e/scripts/deploy/sim2sim.py#L774-L788)。注明实际模式、完成状态和误差，区分本地结果与作者报告。 |
| D15 · 01-19 | 关节角都已知，骨盆姿态为什么还会变？ | 比较支撑与腾空，建立浮动基座和接触力的物理图像。沿同一帧分开根姿态、关节状态与机身角速度，再把重力写到机身坐标系。 | 以 [仿真读数](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/blob/f8f60d7bbdba68468c050ef100af02d752ca238e/scripts/deploy/sim2sim.py#L236-L266) 和 [重力投影](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/blob/f8f60d7bbdba68468c050ef100af02d752ca238e/src/supermimic/deploy/core.py#L29-L37) 解释坐标方向和四元数排列。核对 [单帧拼接](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/blob/f8f60d7bbdba68468c050ef100af02d752ca238e/src/supermimic/deploy/core.py#L156-L163) 中每一组输入的物理来源。 |
| D16 · 01-20 | 怎样从一个数追溯到某关节某时刻？ | 由五组物理量复原 93 维单帧，再处理首帧填充、历史更新、切片与展开。沿用同一份推理程序整理历史输入。 | 对照 [观测定义](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/blob/f8f60d7bbdba68468c050ef100af02d752ca238e/src/supermimic/deploy/core.py#L22-L26) 和 [历史构造](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/blob/f8f60d7bbdba68468c050ef100af02d752ca238e/src/supermimic/deploy/core.py#L165-L176)，解释为什么直接逐帧展开也有 930 项，却会改变输入含义。 |
| D17 · 01-21 | 策略怎样同时看到过去和未来？ | 区分历史观测与参考表。追踪未来十帧、片尾截取、批次维度和精度转换，接入同一个 ONNX 策略。 | 对照 [未来帧](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/blob/f8f60d7bbdba68468c050ef100af02d752ca238e/src/supermimic/deploy/core.py#L178-L181)、[推理](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/blob/f8f60d7bbdba68468c050ef100af02d752ca238e/src/supermimic/deploy/core.py#L128-L141) 和 [策略调用](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/blob/f8f60d7bbdba68468c050ef100af02d752ca238e/src/supermimic/deploy/core.py#L191-L205)，说明 930 与 680 两组输入如何产生 29 个动作。保留同一输入作后续核对。 |
| D18 · 01-22 | 网络输出怎样影响电机力矩？ | 用一个关节推导动作缩放、默认角和由 PD 力矩限制得到的目标角区间。区分目标裁剪、仿真力矩饱和与原始动作回存。 | 将 [目标计算](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/blob/f8f60d7bbdba68468c050ef100af02d752ca238e/src/supermimic/deploy/core.py#L211-L223) 接回 [状态更新](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/blob/f8f60d7bbdba68468c050ef100af02d752ca238e/src/supermimic/deploy/core.py#L197-L209)。检查哪些限制被配置启用，说明下一帧历史里保存的动作。 |
| D19 · 01-23 | 两次策略更新之间机器人怎样运动？ | 沿一次 G2 仿真看状态读取、策略步、命令延迟和多个物理子步。将前几天同一程序的观测、目标、推理、动作转换接起来。 | 按 [G2 循环](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/blob/f8f60d7bbdba68468c050ef100af02d752ca238e/scripts/deploy/sim2sim.py#L726-L743) 与 [物理步](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/blob/f8f60d7bbdba68468c050ef100af02d752ca238e/scripts/deploy/sim2sim.py#L655-L675) 解释目标不变时力矩为何仍变。用同一帧输入核对自写程序与原版，保存结果供 D27 复用。 |

## 四　SuperMimic · 官方训练原理

读 [官方仓库说明](https://github.com/HybridRobotics/supermimic/blob/9de62fb7f905fbe9510e0a18256cd39c945c66d5/README.md#L1-L6) 指向的[论文](https://arxiv.org/abs/2610.28480)和官方训练实现。只沿一段状态序列分析。D24 先演算两步依赖，D25 再回到实际计算图，D26 单独处理价值估计。

| 计划日 | 当天要解释的问题 | 分几步讲清 | 项目依据与收束 |
|---|---|---|---|
| D20 · 01-25 | 策略怎样从仿真经验中改进？ | 沿同一段动作切换到官方训练。对照论文和训练循环，辨认环境采样、经验存储、世界模型更新与策略更新，区分训练数据和部署输入。 | 由 [经验收集](https://github.com/HybridRobotics/supermimic/blob/9de62fb7f905fbe9510e0a18256cd39c945c66d5/src/supermimic/runners/supermimic_runner.py#L331-L355) 和 [更新顺序](https://github.com/HybridRobotics/supermimic/blob/9de62fb7f905fbe9510e0a18256cd39c945c66d5/src/supermimic/runners/supermimic_runner.py#L579-L606) 追踪一批数据，说明谁提供监督、谁提供回报。不要把官方默认配置直接套给 e24。 |
| D21 · 01-26 | 第二步预测从哪个状态出发？ | 固定一个训练窗口，分清表示状态、辅助状态、动作和仿真条件。先走一步，再用预测结果递推，核对时间轴与监督目标。 | 对照 [输入切片](https://github.com/HybridRobotics/supermimic/blob/9de62fb7f905fbe9510e0a18256cd39c945c66d5/src/supermimic/learners/wm_learner.py#L112-L133) 和 [多步预测](https://github.com/HybridRobotics/supermimic/blob/9de62fb7f905fbe9510e0a18256cd39c945c66d5/src/supermimic/learners/wm_learner.py#L152-L167) 说明动作序列最后一步为何未计分，以及误差如何向后传播。 |
| D22 · 01-27 | 不同物理量的误差如何合成损失？ | 沿同一预测窗口分组，推导平方误差、组均值、宽度和权重，再走到参数更新。区分训练日志中的组误差与总损失。 | 从 [损失计算](https://github.com/HybridRobotics/supermimic/blob/9de62fb7f905fbe9510e0a18256cd39c945c66d5/src/supermimic/learners/wm_learner.py#L176-L191) 回到 [更新与统计](https://github.com/HybridRobotics/supermimic/blob/9de62fb7f905fbe9510e0a18256cd39c945c66d5/src/supermimic/learners/wm_learner.py#L127-L143)。解释改变一个组的宽度或权重会影响哪些量，以及损失减少能说明什么。 |
| D23 · 01-28 | 为什么关节角很接近，动作仍可能很差？ | 从落地瞬间建立跟踪目标，区分全局与相对位姿、动作变化、关节越界。沿配置辨认误差、权重、奖励和时间步。 | 对照 [目标对齐](https://github.com/HybridRobotics/supermimic/blob/9de62fb7f905fbe9510e0a18256cd39c945c66d5/src/supermimic/utils/tracking_reward.py#L58-L69) 和 [奖励合成](https://github.com/HybridRobotics/supermimic/blob/9de62fb7f905fbe9510e0a18256cd39c945c66d5/src/supermimic/utils/tracking_reward.py#L70-L92)，解释两项误差如何进入单步奖励。查实际启用项和符号，不能只凭名称推断。 |
| D24 · 01-29 | 当前动作怎样影响下一步奖励？ | 从两步预测展开状态、动作、奖励与折扣回报。先推直接影响，再沿状态与后续动作推间接影响。交代固定量和近似条件。 | 用 [状态与奖励](https://github.com/HybridRobotics/supermimic/blob/9de62fb7f905fbe9510e0a18256cd39c945c66d5/src/supermimic/envs/world_model_env.py#L90-L108)、[回报累加](https://github.com/HybridRobotics/supermimic/blob/9de62fb7f905fbe9510e0a18256cd39c945c66d5/src/supermimic/learners/policy_learner.py#L89-L101) 对齐时刻。将两步推导里的每一条依赖对应到实际张量，辨认终止概率的影响。 |
| D25 · 01-30 | 冻结世界模型后，策略为什么还能更新？ | 从上次的链式法则进入 PyTorch。分清参数求导、输入求导和截断计算图。分别追踪回报与记录副本，再核对损失符号及更新对象。 | 分轮读 [冻结参数](https://github.com/HybridRobotics/supermimic/blob/9de62fb7f905fbe9510e0a18256cd39c945c66d5/src/supermimic/learners/policy_learner.py#L67-L72)、[策略更新](https://github.com/HybridRobotics/supermimic/blob/9de62fb7f905fbe9510e0a18256cd39c945c66d5/src/supermimic/learners/policy_learner.py#L91-L108)。解释哪条路径仍能传递梯度，哪份数据交给后续价值学习。 |
| D26 · 02-01 | 预测窗口结束后，未来收益怎样估计？ | 区分任务终止和人为截断。比较纯反向传播与带 Critic 的实现，推导末端价值、回报递推和拟合目标，再与机械臂 MPC 比较。 | 对照 [基础实现](https://github.com/HybridRobotics/supermimic/blob/9de62fb7f905fbe9510e0a18256cd39c945c66d5/src/supermimic/learners/policy_learner.py#L112-L124)、[价值估计](https://github.com/HybridRobotics/supermimic/blob/9de62fb7f905fbe9510e0a18256cd39c945c66d5/src/supermimic/learners/policy_learner.py#L149-L168) 和 [逆序递推](https://github.com/HybridRobotics/supermimic/blob/9de62fb7f905fbe9510e0a18256cd39c945c66d5/src/supermimic/learners/policy_learner.py#L33-L42)。先查选用的学习器，再说明何时加入末端价值。 |

## 五　复现核对与成果整理

| 计划日 | 当天要解释的问题 | 分几步讲清 | 项目依据与收束 |
|---|---|---|---|
| D27 · 02-02 | 怎样证明自己复现了推理过程？ | 回到 e24 同一动作、同一配置。沿 D19 的对照结果定位首处分歧，必要时补齐原定推理代码。沿用已有仿真状态准备一段 G1 演示。 | 以 [单步输出](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/blob/f8f60d7bbdba68468c050ef100af02d752ca238e/src/supermimic/deploy/core.py#L191-L209) 和 [仿真指标](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/blob/f8f60d7bbdba68468c050ef100af02d752ca238e/scripts/deploy/sim2sim.py#L774-L788) 区分逐项一致与整段跟踪质量。分别标明自写、复用、已核对和待验证部分。 |
| D28 · 02-03 | 换一个环境能否重现两段演示？ | 用已有文件和记录核对两套项目的版本、模型、启动入口、输入输出和关键依赖，整理可复现说明。只补真正缺失的步骤。 | 对照 [机械臂入口](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/README.md#L14-L27) 与 [人形资源](https://github.com/NJU-R-L-Group-Embodied-Lab/SuperMimic-Repro-Sim2Real/blob/f8f60d7bbdba68468c050ef100af02d752ca238e/docs/REAL_ROBOT_LEAN35KFS.md#L21-L28)，核查自己的脚本、日志、演示与未解决限制能否逐项对上。 |
| D29 · 02-04 | 如何把项目成果讲清楚？ | 围绕两个项目各选一个技术决策，用任务、推理、实现、结果和局限组织说明。把实际贡献写进简历，沿数据追到对应代码。 | 从两份复现说明和演示反查每一项结论。区分已有基线、个人实现、复用策略与理论学习。没有证据的数字或经历不写入成果。 |

## 教材怎样配合项目

以下是导师找正文的入口。教材章节随具体问题选取，学生无需另读一轮。

| 问题 | 备课入口 |
|---|---|
| 绑定方法、数组与引用 | 《Think Python》第 9 章的 Aliasing 和第 15 章的方法调用。《Python Data Science Handbook》第 2 章的数组属性、重塑和广播 |
| 重力、模型和反馈 | 《Modern Robotics》第 8.8 节与第 11 章。《C++ Primer Plus》第 8 章引用变量。Pinocchio 和 Eigen 接口以项目版本为准 |
| 预测与约束 | Rawlings 等《Model Predictive Control》第 1 章的离散模型与约束、第 2 章的非线性控制问题。推导要和项目采用的模型、时域与求解器逐项对照 |
| 浮动基座和接触 | ETH《Robot Dynamics》3.7，注意所选接触力方向与方程符号 |
| 模型学习、梯度与价值 | 《动手学深度学习》2.4–2.5 的链式法则和自动微分。Sutton 与 Barto《强化学习》第 6、13 章用于理解自举和策略目标。具体损失及梯度路径回到官方代码核对 |

### ROS 2

**桑欣《ROS 2机器人开发：从入门到实践》** 是 ROS 2 主教材，使用项目「源」中的版本。节号按机械工业出版社[第 1 版目录](https://ebooks.cmpbook.com/detail?id=26820)核对，ISBN 978-7-111-75806-8。备课时先查项目版正文。若版次或分页不同，按主题重新定位并以实读内容为准。

下表供导师按问题选读。书中的移动机器人示例用于解释通用机制，课堂沿用 AGIMUS Lite 的机械臂、配置和日志。无需另做书中项目。

| 计划日 | 备课入口 | 回到原项目核对 |
|---|---|---|
| D01 回顾、D02 | §2.1.1 节点，§3.1、§3.2.1–3.2.2 话题与 Python 收发，§3.4.2 自定义接口，§10.1.1–10.1.2 QoS | 观测器与控制器各自订阅。用 [D02](lessons/D02.md) 的三组计数区分记录样本与控制更新。 |
| D02、D04 | §2.5.3、§10.2.1 回调与执行器，§4.1.2、§4.4.1、§4.6.2 参数和启动传参 | 从配置追到控制周期。沿两帧测量区分预定周期、实际处理时刻与消息时间戳。 |
| D03 | §6.2、§6.3.2 URDF 与惯性，§10.1.1–10.1.2 QoS 策略及兼容性 | 查看 [模型订阅](https://github.com/15937-ass/new-arm-control/blob/629d1cafcb69f8cf412e08d50c5b720d68c3a332/src/agimus_lite/agimus_lite/controllers/pd_plus.py#L100-L109) 对 `/robot_description` 的设置，解释模型晚于测量就绪时如何处理。 |
| D05、D06 | §3.4.2、§3.3.2 消息与 C++ 订阅，§6.5.1–6.5.4 控制接口 | 沿 `Control` 区分 Python 发布、C++ 回调、控制器更新和命令接口写入。 |
| D10、D11 | §3.1、§10.2.1 复用通信和调度概念。若需讨论多路数据对齐，可查 §10.5.1 | 区分求解耗时、控制周期与距离采样间隔。用实际记录核对时间来源。 |
| D12 | §5.1、§5.2.3 变换方向与 Python 查询 | 从 [变换查询](https://github.com/15937-ass/new-arm-control/blob/629d1cafcb69f8cf412e08d50c5b720d68c3a332/src/agimus_lite/agimus_lite/perception/apriltag_pose.py#L19-L36) 追到 `PoseStamped`，核实参考系和时间。 |
| D13 | §4.1.1、§4.2.3–4.2.4 请求和应答，§3.1 状态话题。夹爪 Action 另核对 Humble 文档和实现 | 区分[启动请求与状态发布](https://github.com/15937-ass/new-arm-control/blob/629d1cafcb69f8cf412e08d50c5b720d68c3a332/src/agimus_lite/agimus_lite/tasks/pick_place/node.py#L16-L36)、[夹爪目标与结果](https://github.com/15937-ass/new-arm-control/blob/629d1cafcb69f8cf412e08d50c5b720d68c3a332/src/agimus_lite/agimus_lite/tasks/pick_place/franka_gripper_client.py#L14-L28)以及实际放置结果。 |
| D28 机械臂复现 | §2.2–2.4 功能包和工作空间，§4.6 Launch，按需查 §1.4.5 环境变量 | 复现遇到差异时，核实哪个启动入口加载了哪一份配置。 |
