# 当前学习状态

## 下次开课

- 2027-01-02（北京时间）D01 教学内容已讲完，已完成 1/29 个计划单元（教学完成，非掌握测评）。已在对话中给出结课提醒。
- 下一单元为 **D02 · 前两帧传感器消息**，计划日 01-04；从 `sensor_callback` 的 L184–192 开始，区分 q0、t0_sensor、q_m、dq_m 的更新时机。若学生仍有 D01 疑问先补讲。
- SuperMimic 尚未开始，入口为 D14。切换项目时保留两边的实际断点。自主阅读不设进度。

## AGIMUS Lite

上次入库的学习记录为 2027-01-02，见 sessions/2027-01-02.md。D01 已讲解，未确认独立掌握。

源码核实基线：9e605c04fb7f4e34a6fd1b0d04e55636e90259f9（main，pd_plus.py blob 87b55de1fbfe1b59ed92beb3bec02325b73b9142）
当前项目：AGIMUS Lite
当前模式：PD+ 动力学控制
阶段：4 核心源码精读（正在返工补足基础）

| 阶段 | 进度 |
|---|---|
| 1 实际任务 | 已介绍 PD+ 关节轨迹跟踪 |
| 2 数学原理 | 用户 12-27 明确说 PD+前馈数学模型已学完；具体子知识掌握程度见 KNOWLEDGE |
| 3 工程架构 | 已讲整体数据流及 ROS2 发布订阅、回调与执行器机制，待后续巩固 |
| 4 核心源码 | 正在重新精读 Python 控制器 |
| 5 实验 | D01 概念课无必需实验；无实际运行或独立实验结果 |

## 唯一恢复断点
文件：src/agimus_lite/agimus_lite/controllers/pd_plus.py
类：PDPlusController
函数：`sensor_callback`（下一单元）
已细讲范围：L1–44（历史记录）、L79–97（2027-01-02，发布器和订阅器）；运行入口与定时器仅作机制引用。
下一小节按 D02 从 [L184–192](https://github.com/15937-ass/new-arm-control/blob/9e605c04fb7f4e34a6fd1b0d04e55636e90259f9/src/agimus_lite/agimus_lite/controllers/pd_plus.py#L184-L192) 开始。L45–78、L98–183 中未精读的内容按需补充，不默认已掌握。

## 待补内容
- ROS2 发布订阅、话题名称、消息类、回调、执行器及 QoS 已讲，未确认独立掌握；参数获取、Service、Action、ros2_control 待学。
- Python 类、继承、self、super() 已讲，尚无独立运用证据；遇到新用法适量复习。
- C++ LFC、Pinocchio 重力计算、状态差、Eigen head/tail/noalias 曾粗讲，未完成细读；当前不跳转。
- Pinocchio 模型初始化、构型转换待学。
- D07 已列出 LFC 上游源码，届时核对本地依赖版本和路径；README 指明可用 dependencies/fetch-sources 获取锁定源码。不要把猜测路径记为已确认。
- D05 沿用原跟踪数据核对一帧力矩，无需额外的参数扫描。
