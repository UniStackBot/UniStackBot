# v0.0.2 契约冻结

这是 19 包核心工作区 / 21 包完整工作区的开发验证基线，保留 [v0.0.1 历史清单](contract_freeze_v0.0.1.md)。核心实时组件、插件准入及硬件栈可独立用纯 CMake 构建；整机编排由 ROS 2 与 ros2_control 执行。本版不代表真机认证。

## 算法、时间与多通道

- 控制算法 ABI 为 v6，CMake 包版本为 6.0.0，采用 SameMajorVersion。插件用 `find_package(unistackbot_contract 6 CONFIG REQUIRED)` 构建。旧 ABI 需要重新编译；加载器在创建实例前校验版本。锁定五方法签名、视图布局及生存期，并保留 AlgorithmBase 和 C 导出宏。Ruckig 仍为按需组件，不是统一控制路径的必经门。见[插件接入指南](../guides/writing_control_algorithm_plugin.md)。
- `ClockDomain`、`Timestamp` 与 `tryDiffNs` 约束同域、有效且顺序正确的时间差。以 high32/low32 两路承载 64 位时间戳，不把完整纳秒计数装进单个双精度值。见[时间契约](timing_and_time_contract.md)。
- `position`、`velocity`、`effort`、`stiffness`、`damping` 分别占位 0、1、2、4、5，完整掩码为 `0x37`。刚度和阻尼需要配置上限 `max_kp` 和 `max_kd`；恢复和热切换按安全默认增益重锚，不沿用陈旧的动态增益。只声明后端实际消费的通道。
- 保留 [18 个 ROS 接口及 RobotClient](interfaces/external_ros_api.md)、`unistackbot.robot/2`、`unistackbot.hardware/2` 与对应旧版兼容路径。模型、拓扑、现场总线配置和算法参数分开维护。见[跨仓配置指南](../guides/controller_config_guide.md)。

## 实时安全、宿主与观测

- Mock 和 Real 使用 `unistackbot_control_node`。收到退出信号后先排空在途管理回调，再停止并 join RT 循环，然后调用 ROS shutdown。Humble 管理回调可能等待下一控制拍，不得先切断 RT。MuJoCo 和 Gazebo 仍由各自后端托管。P32 在 G1 上验证 50/50 正常停机和 10/10 早停机，这不是对任意非协作阻塞的驱动或回调的担保。
- `runtime.threading.cm` 调度落在 `cm_rt`，权限不足明确降级。急停与恢复使用隔离的受理路径，异步输出以 TTL 看门狗保护。关节状态广播默认封顶 50 Hz，详见[配置参考](config_reference.md)。
- SPSC 最新值交接统一使用三槽原子交换，前序回归 common TSan 19/19 未报数据竞争。T1–T4 因果链与 500 Hz 本机回环用于区分采样、执行、采纳和总线等待。三主站时序遥测配合 Deadline Guard。
- 日志统一走 ulog，消息槽 512 B、正文最多 511 B。遵循 [34 条 C++ 规范](../guides/cpp_style_guide.md)，以[风格与日志脚本](../../test/check_cpp_style.py)防回退。

## v0.1.0 发布前仍需实证

- 在目标 PREEMPT_RT 工控机真实满载下验证物理电机和机械臂闭环 WCET、抖动和失鲜降级，完成力矩/阻抗标定。
- R1 Pro 当前发布树的 36 个网格均逐字节匹配 GalaxeaManipSim@abe7f516，随附 Apache-2.0 LICENSE、NOTICE 和适配声明。Piper 剩余 13/22 个未匹配上游哈希的网格仍待溯源复核，模型能加载不代表来源或授权已经确认。
- 按真机度量决定是否启用 `time_grid` 相位协调。本机测试的相位分摊现象不能替代真机验证。
