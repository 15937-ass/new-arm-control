# 当前学习状态

## 下次从这里接

**AGIMUS Lite · PD+ · D02 第 1 讲**　观测程序记下的 5,614 组力矩测量，能说明控制器执行了多少次测量回调？

- 上次学习日为 2027-01-02（北京时间）。D01 按当时安排已讲、已提醒收尾。只确认讲授发生，未测评掌握程度，实际用时未知。本次调整没有新增授课、仿真或学生独立实现。
- 下一个计划学习日为 01-04，周日休息。学生提前主动续学也从这里开始。先看 [D02 备课](lessons/D02.md) 第一讲，拿 [旧仿真记录](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/experiments/results/comparison/lite_pd_plus.json#L11-L16) 中 5,614、977、300 三组计数做引子。第一轮只精读 [Observer.on_sensor 第 130–136 行](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/experiments/verify.py#L130-L136)，解释“哪一段代码使计数加一”。区分观测器和控制器。首轮结束后仍有后续内容。
- 第一讲备课先读[桑欣《ROS 2机器人开发：从入门到实践》](DAILY_PLAN.md#ros-2)的 §3.1 和 §3.2.2，回顾话题和 Python 订阅。用它解释观测器和控制器为何各有自己的回调，再凭 `append` 的位置判断 5,614 究竟数了什么。暂不展开完整的执行器调度。
- 之后接消息来源、两类触发事件、两帧状态变化与控制计算。原来计划精读的 [PDPlusController.sensor_callback 第 184–192 行](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/src/agimus_lite/agimus_lite/controllers/pd_plus.py#L184-L192) 保留在这条主线中。若已能解释前面的机制，按实际反馈提前进入。不要整天重复 D01，也不要将备课表标为已学。
- 每轮约 15–20 分钟，按当天约 4.5 小时的学习量动态推进。仅以当前记录为断点，日历和旧日志中的下一步供回溯。教材自主顺读另计。

## AGIMUS Lite

[上次学习记录](sessions/2027-01-02.md) · [逐日计划](DAILY_PLAN.md) · [知识索引](KNOWLEDGE.md)

| 阶段 | 当前证据 |
|---|---|
| 实际任务 | 已介绍 PD+ 关节轨迹跟踪 |
| 数学原理 | 12-27 确认 PD+ 前馈整体模型已学，子项状态见知识索引 |
| 工程架构 | 已讲总体数据流、ROS 2 发布订阅、回调和执行器，需结合实际计数巩固 |
| 核心源码 | 当前阶段。`pd_plus.py` 第 1–44、79–97 行已精读。启动、定时器、控制消息只作机制引用，其他未精读部分按需补 |
| 实验 | D01 没有本轮独立运行结果。仓库既有基线只作学习材料，不能当作本次个人实测 |

源文件为 `src/agimus_lite/agimus_lite/controllers/pd_plus.py`。上课时核实的提交为 `9e605c04fb7f4e34a6fd1b0d04e55636e90259f9`，本次备课复核至 `831ccffb5425bf246091dda9a193c4169bdf09af`，该文件的 Git blob 仍为 `87b55de1fbfe1b59ed92beb3bec02325b73b9142`。后续按最新源码复核行号。

### 尚需跟进

- Python 的绑定方法、`self`、继承和 ROS 2 发布订阅只记已讲。参数取值、NumPy 数组、模型初始化和构型转换在相关课中落实。
- 第 45–78、98–183 行中尚未精读的内容随问题补足。C++ LFC、Eigen 分块、Pinocchio 状态差和重力处理曾粗讲，D05–D06 再细读，依赖版本见 [锁定表](https://github.com/15937-ass/new-arm-control/blob/831ccffb5425bf246091dda9a193c4169bdf09af/dependencies/sources.tsv#L1-L4)。未核实本机依赖路径。
- 若要核对一帧 PD+ 力矩，须使用同次运行中彼此对齐的原始状态与参考。现有统计摘要无法直接还原该帧，缺资料时只记录已核实的部分。

## SuperMimic

尚未开始，D14 由第三方 e24 的 CPU 仿真进入。官方训练原理另有安排。两边共享编程与数学基础，分别保存项目断点。
