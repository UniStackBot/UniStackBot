# UniStackBot v0.0.1 契约冻结清单

六仓使用同名标签 `v0.0.1`。集成时一并检出，避免将新消息生成物与旧控制器混用。更改下列边界前应明确兼容性、迁移路径与回归范围。

## 设计哲学与防泛化原则

**不得将机械臂位置控制中成功的经验（如强制经 Ruckig 整形、一刀切位置锁停）提升为所有机器人、所有控制算法必须遵守的全局控制规律。**

例如，机械臂位置关节可以保持实测位置，底盘驱动轮可以将速度目标归零。框架统一处理急停锁存、命令拒收和恢复流程，具体停稳策略按资源配置。

| 层次 | 职责 |
|---|---|
| 控制器（算法） | 决定如何控制 |
| 框架 | 保证控制能够正确执行 |
| 通信 | 保证信息及时交换 |
| 驱动器 | 实现局部物理控制 |
| 机器人 | 按照物理规律运动 |

**三条设计原则**

1. 统一控制条件，不统一控制思想。
2. 统一执行契约，不统一执行实现。
3. 约束不合理的物理行为，但不限制合理的控制流派。

## C++ 控制算法

- 冻结 `unistackbot_contract` 的 ABI v5，包括 `ControlAlgorithm` 方法签名、输入输出布局、通道掩码与 Span 生存期。视图引用由调用方管理的缓冲区，插件不得跨周期持有。
- 实现 `AlgorithmBase` 的 `onInit` 和 `onStep`，使用 `UNISTACKBOT_EXPORT_ALGORITHM` 导出。动态库校验 ABI 版本，创建与销毁须由同一动态库配对执行。详见[插件指南](../guides/writing_control_algorithm_plugin.md)。
- **Ruckig 仅按需使用**。`unistackbot_common::ruckig` 可由具体算法链接，例如内置关节位置适配器。禁止在 `UnifiedController` 或 `AlgorithmRuntime` 核心路径强制插值或引入 Ruckig 依赖。外部直接参考仍须通过限位、时效与保护检查。

## 配置和资源

| 变化 | 归属 | 稳定边界 |
|---|---|---|
| 形态与自由度 | 模型仓的 URDF、`unistackbot.robot/2` | 按名称绑定关节、传感器、通道与资源组，切换时由控制器管理器交接所有权 |
| 控制流派 | 进程内算法或进程外客户端 | ABI v5 与 ROS 命令、观测、回执，不为算法增加控制器分支 |
| 协议与接线 | `unistackbot.hardware/2`、总线主站和协议实现 | 按总线装配，设备特有字段不进入公共控制接口 |
| 执行后端 | `robot.launch.py` 与硬件插件 | 同一资源契约支持 mock、MuJoCo、Gazebo 与 real，具体能力受模型和驱动约束 |

机器人清单与硬件配置均保留 `/1` 兼容。硬件配置继承只允许同一版本。部署前用 `dump_robot_config.py` 核对来源、限位与总线。参见[配置字段手册](../guides/controller_config_guide.md)。

## ROS 2 和 Python

接口仓的包名为 `unistackbot_interface`。冻结以下字段定义、枚举与准入语义，详见[对外 ROS API](interfaces/external_ros_api.md)。

| 范围 | 类型 | 接口 |
|---|---|---|
| 控制命令及嵌套数据 | msg | Command、ControlIdentity、InterfaceReference、EndEffectorTarget、EndEffectorOffset |
| 反馈、计划终态与告警 | msg | ControlState、PlanFinalState、SystemAlert |
| 控制服务 | srv | SubmitCommand、CommandReceipt、EmergencyStop、Recover |
| 通用状态预留及嵌套数据 | msg | RobotStatus、MotorStatus、WrenchStatus、CollisionStatus、WheelTwist、PlanStatus |

共 14 个消息和 4 个服务。预留类型可用于产品集成，框架不保证为每个类型发布话题。仿真包自有服务单独统计。

Python 入口为 `from unistackbot_demo import RobotClient`。支持上下文管理器和共享节点两种方式，独立使用时由客户端负责后台执行，共享节点由调用方负责 spin。冻结以下常用操作。

- 连接与观测使用 `wait_ready()`、`get_state()` 和 `close()`。
- 连续目标使用 `send_positions()`、`send_velocities()`、`send_efforts()` 或 `send_refs()`。请求准入回执使用 `submit_positions()`。准入成功与物理到位分开核验。
- 停止和诊断使用 `stop()`、`estop()`、`recover()`、`dump_flight_recorder()`。解除急停激活态后仍须显式恢复，禁止自动重放旧目标。

## v0.0.1 实验验证边界

### 已完成的实验验证

| 验证对象 | 实验范围与结果 |
|---|---|
| 模型与仿真 | `piper`、`xarm7`、`xarm7_dual`、`r1_pro`、`g1` 五款机型通过模型和配置核验、Mock 闭环与 MuJoCo 物理仿真闭环。`g1` 使用悬吊台架模型。 |
| 多控制器并发 | 分域控制与全身控制之间通过严格双向热切验证，覆盖 `xarm7_dual` 的 7+7 ↔ 14 轴、`r1_pro` 的四域 ↔ 24 轴和 `g1` 的五域 ↔ 29 轴。 |
| 控制通道与虚拟总线 | `r1_pro` 验证了位置与速度混通道控制。CAN-FD 主站通过 `vcan` 虚拟总线与模拟电机的环回测试。 |
| 本机 UDP 聚合板 | 三轮实时环回每轮均捕获至少 3,774 帧，扣除端口号后分别为 3,804、3,797、3,802 帧。另用纯几何 URDF 和 `hardware/2` 自动生成 `RobotSystem`，验证目标跟踪、急停锁存和两步恢复。 |
| 实时执行与诊断 | 60 轴 `inline_rt` 热路径测得 `heap_calls = 0`。验证了 1 kHz 双环 MCAP 黑匣子和 `supervisor_node` 对控制器、设备、总线三域告警的聚合。 |
| 独立运行 | 零 ROS 组件通过纯 CMake 独立构建，内置算法插件通过三关准入测试。 |

### 尚未完成真机闭环认证的项目

以下项目须在目标设备上单独验证。架构设计、仿真和本机环回结果均不能替代这些实测结论。

- 在运行 `PREEMPT_RT` 的目标工控机上，长时间满载测量最坏执行时间（WCET）与周期抖动。
- 在真实电机上标定 `effort` 力矩与阻抗高频闭环。
- 用 `g1_freebase.xml` 验证双足人形自由浮基座的动态平衡步态，再开展真机步态与 `delegate_to_algorithm` 自主收势实验。
- 在多总线真机现场验证电磁干扰和掉线工况，并对多种硬件形态开展长期耐久测试。

## 部署边界

全量工作区 22 包，省略可选运动学仓为 20 包。实时周期、调度权限、串口时隙余量与资源隔离须在目标机复核。硬件示例仅供接线建模，模型许可按各自上游文件确认。参见[测试入口](../../test/README.md)与[实时部署](../guides/linux_rt_guide.md)。
