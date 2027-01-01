# 当前学习状态

## 下次开课

- 排程更新于 2027-01-01（北京时间）。[逐日计划](DAILY_PLAN.md)从 01-02 的 D01 开始。新计划尚未开始，已完成 0/29 个计划单元，未给出结课提醒。
- 下一单元为 **D01 · 一帧关节数据怎样进入 Python**。先报当天目标，随即从下列订阅片段开始。终点是讲清注册时传入方法对象，消息到达后由执行器调度回调。达到终点按[教学协议](README.md)主动提醒并保存，再次开课接 D02。
- SuperMimic 尚未开始，入口为 D14。切换项目时保留两边的实际断点。自主阅读不设进度。

## AGIMUS Lite

上次入库的学习记录为 2026-12-28。以下开课入口按新计划调整，未据此提升知识等级。

源码核实基线：cff2da66e0dcf00c141c8c24663a9fd61320b5cd（main）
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
函数：`__init__`
上次入库的细讲范围：L1–44（历史对话记录，未确认独立掌握）
下一小节按 D01 从 [L88–97](https://github.com/15937-ass/new-arm-control/blob/cff2da66e0dcf00c141c8c24663a9fd61320b5cd/src/agimus_lite/agimus_lite/controllers/pd_plus.py#L88-L97) 的 self.create_subscription 开始。先看 Sensor、sensor 和 self.sensor_callback，再看 QoS 与覆盖选项。L46–87 没有逐项掌握证据，参数获取、属性访问及发布器在遇到时补足，不默认重讲整段。

## 待补内容
- ROS2 节点、参数、话题、消息、发布者/订阅者、回调的具体机制；不得默认掌握。
- Python 类、继承、self、super() 已讲，尚无独立运用证据；遇到新用法适量复习。
- C++ LFC、Pinocchio 重力计算、状态差、Eigen head/tail/noalias 曾粗讲，未完成细读；当前不跳转。
- Pinocchio 模型初始化、构型转换待学。
- D07 已列出 LFC 上游源码，届时核对本地依赖版本和路径；README 指明可用 dependencies/fetch-sources 获取锁定源码。不要把猜测路径记为已确认。
- D05 沿用原跟踪数据核对一帧力矩，无需额外的参数扫描。
