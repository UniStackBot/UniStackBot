# 框架架构

核心五仓的 20 个包提供统一入口 robot.launch.py、UnifiedController 与 ABI v5 算法运行时。加入 [算法仓](https://github.com/UniStackBot/unistackbot_algorithms) 后共 22 包。

- [接口规范](interfaces/README.md) 用于核对当前 ROS 消息、配置与运行期行为。
- [设计说明](design/README.md) 说明资源归属、控制周期与仿真后端。
- [专题参考](reference/README.md) 涵盖硬件、实时软件和轮式机械臂。
- [v0.0.1 契约冻结](contract_freeze_v0.0.1.md) 列出跨仓兼容边界和发布检查项。
- [时间与实时性契约](timing_and_time_contract.md) 定义采样、计算、写回和发送的测量边界。
- [开发者文档](../README.md) 提供可运行的接入步骤。
