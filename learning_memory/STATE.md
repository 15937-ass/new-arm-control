# 当前学习状态

更新：2026-12-28（北京时间）
源码核实基线：dc9eeda073321c6f9d1e695e18f38fc837926a50（main）
当前项目：AGIMUS Lite
当前模式：PD+ 动力学控制
阶段：4 核心源码精读（正在返工补足基础）

| 阶段 | 进度 |
|---|---|
| 1 实际任务 | 已介绍 PD+ 关节轨迹跟踪 |
| 2 数学原理 | 用户 12-27 明确说 PD+前馈数学模型已学完；具体子知识掌握程度见 KNOWLEDGE |
| 3 工程架构 | 已讲整体数据流，但 ROS2 通信机制仍待基础讲解 |
| 4 核心源码 | 正在重新精读 Python 控制器 |
| 5 实验 | 本学习单元未确认独立实验结果 |

## 唯一恢复断点
文件：src/agimus_lite/agimus_lite/controllers/pd_plus.py
类：PDPlusController
函数：__init__
最近一次细讲范围：L1–44（历史对话记录，未确认独立掌握）
下一小节：L46–54（以 # Obtain the parameter value、self.moving_joint_names、self.amplitudes 定位）；先讲 ROS2 参数声明 vs 获取、链式调用、对象属性、返回类型和 np.array，再解释实际数据。随后 L55–69；发布订阅 L78 以后另开单元。
上述文件及行号已在基线源码核实；实际学习断点来自此前对话。

## 待补内容
- ROS2 节点、参数、话题、消息、发布者/订阅者、回调的具体机制；不得默认掌握。
- Python 类、继承、self、super() 已讲，尚无独立运用证据；遇到新用法适量复习。
- C++ LFC、Pinocchio 重力计算、状态差、Eigen head/tail/noalias 曾粗讲，未完成细读；当前不跳转。
- Pinocchio 模型初始化、构型转换待学。
- LFC 上游源码版本与本地路径仍待核实；README 指明可用 dependencies/fetch-sources 获取锁定源码。不要把猜测路径记为已确认。
- 之后按控制器代码和实际数据流逐段推进，完成后再做参数对比实验。
