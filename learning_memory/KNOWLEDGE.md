# 知识状态索引

更新：2027-01-02。等级定义见 README。初始记录保守，来自项目历史对话；不是测评结果。? 表示没有可靠记录。日期为最近证据日期。通用知识可复用到其他机器人项目。备课示例和历史运行报告不改变等级。

| ID | 知识 | 等级 | 证据/教学提示 |
|---|---|---:|---|
| CTRL-01 | 机器人动力学 M、C、g | 2 | 12-27 已讲；数学背景下简短衔接 |
| CTRL-02 | PD 反馈与前馈、重力补偿 | 3 | 12-27 用户明确确认 PD+前馈数学模型学完；仅对该整体主题，非独立实现证明 |
| CTRL-03 | PD+/计算力矩控制律设计 | 2 | 12-27 已讲；注意区分不同控制律 |
| CTRL-04 | 固定目标 Lyapunov/LaSalle 稳定性 | 2 | 12-27 已讲；动态跟踪不直接套用 |
| CTRL-05 | P/I/D 作用、高速运动惯性/科氏补偿 | 2 | 12-27 已讨论；未确认独立应用 |
| PY-01 | 基本 Python 语法 | 1 | 基础语法接触过，具体子项无测评 |
| PY-02 | import、模块与包 | 2 | 12-28 pd_plus.py L7–24 已讲 |
| PY-03 | 类、对象、self、构造函数 | 2 | 12-28 L27–29 已讲 |
| PY-04 | 继承、super() | 2 | 12-28 L27–29 已讲；新用法复习 |
| PY-05 | 链式调用、属性访问及返回对象 | 2 | 01-02 发布器、订阅器属性及方法返回对象已讲；其余链式用法按需补充 |
| PY-07 | 函数对象、绑定方法、回调、关键字参数及类型标注 | 2 | 01-02 已讲函数传参、self 自动绑定、Callable 与返回值标注、调用与注册区别；无独立应用证据 |
| PY-06 | NumPy array、shape、矩阵运算 | 1 | 曾接触；接口和维度需详细解释 |
| CPP-01 | C 基础语法 | 1 | 基础语法接触过，具体子项无测评 |
| CPP-02 | C++ 类、引用、const、模板、智能指针 | ? | 不默认掌握，按实际语句细讲 |
| EIG-01 | Eigen head/tail/noalias、矩阵向量乘 | 1 | 12-28 粗略涉及 LFC，待精读 |
| PIN-01 | Pinocchio 重力补偿 | 2 | 曾解释算法功能；接口/模型数据需复习 |
| PIN-02 | Pinocchio difference、构型空间 | 1 | 粗略涉及，待精读 |
| PIN-03 | Pinocchio model/data 初始化、构型转换 | 0 | 待学 |
| ROS-01 | ROS2 节点 Node | 2 | 12-28 已讲继承 Node；机制需巩固 |
| ROS-02 | 参数 declare_parameter、YAML | 2 | 12-28 L31–44 已讲；获取参数待讲 |
| ROS-03 | get_parameter 与 ParameterValue | 0 | D02 随控制周期读取引入，尚未讲解 |
| ROS-04 | Topic、消息、发布者、订阅者 | 2 | 01-02 已讲 create_publisher/create_subscription、消息类、相对绝对话题及命名空间；无独立应用证据 |
| ROS-05 | callback、executor、QoS | 2 | 01-02 已讲注册与执行、默认 SingleThreadedExecutor、spin、订阅和定时器回调、KEEP_LAST、depth、可靠性及覆盖选项。待用原项目时序巩固，未确认独立应用 |
| ROS-06 | Service、Action、ros2_control 接口 | 0 | 待讲 |
| LINUX-01 | Shell、路径、进程、权限、环境变量 | ? | 零基础讲解默认；按需求补足，未确认掌握 |
| ENG-01 | 编译链接、依赖、软件包、CMake/colcon | ? | 不默认掌握 |
| ENG-02 | VS Code 导航、断点、Git Diff、Jupyter | 1 | 12-28 介绍技巧，未确认实操 |
| AG-01 | AGIMUS Lite 四模式及 PD+ 数据流 | 2 | 12-27 架构已讲；机制仍需细讲 |
| AG-02 | C++ LFC 反馈核心 | 1 | 12-28 粗讲 construct_robot_state、difference、head/tail、反馈表达式；以后精读 |
