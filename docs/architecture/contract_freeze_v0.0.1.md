# UniStackBot v0.0.1 契约冻结清单

六仓使用同名标签 `v0.0.1`。集成时一并检出，避免将新消息生成物与旧控制器混用。更改下列边界前应明确兼容性、迁移路径与回归范围。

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

## 部署边界

全量工作区 22 包，省略可选运动学仓为 20 包。实时周期、调度权限、串口时隙余量与资源隔离须在目标机复核。硬件示例仅供接线建模，模型许可按各自上游文件确认。参见[测试入口](../../test/README.md)与[实时部署](../guides/linux_rt_guide.md)。
