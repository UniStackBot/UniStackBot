# UniStackBot

**[外部开发者上手手册](docs/guides/getting_started.md)** · [测试脚本索引](test/README.md) · [对外 ROS API](docs/architecture/interfaces/external_ros_api.md)

环境安装章节中的启动调优脚本现位于 [test/bench/rt_tune_boot.sh](test/bench/rt_tune_boot.sh)。

**UniStackBot** 是一套以机器人模型和统一控制契约为基础、以纯 C++ 实时控制能力为核心、支持多机器人形态、多控制流派及多硬件与仿真后端的机器人统一实时控制框架。

对上提供 **VLA、RL 和传统控制**的统一接入能力；对下提供**工业总线、设备协议与仿真后端**的统一执行能力；通过 **ROS 2** 和 **`ros2_control`** 接入机器人软件生态，核心实时组件、插件准入工具和硬件总线栈支持独立零 ROS 构建运行。整机多控制器编排使用 `ros2_control`，Mock 和 Real 由 `unistackbot_control_node` 托管。

> **核心架构目标**：最关键的架构目标不是开发更多机器人功能，而是建立稳定的核心控制能力，使**机器人形态、控制流派、通信协议和执行后端**的变化，不必不断向核心框架传播。

| 变化维度 | 稳定隔离边界 | 核心不感知变化的方式 |
|---|---|---|
| **机器人形态** | `unistackbot.robot/2` + URDF 单源 + 动态资源绑定 | 无机型与自由度硬编码（单臂 / 双臂 / 轮式双臂 / 29 轴人形共用同一套控制器） |
| **控制流派** | ABI v6 + `AlgorithmBase` 纯 `dlopen` + `RobotClient` | 传统控制、RL、VLA 全部落在契约之外，支持进程内实时插件与跨进程高频流热切 |
| **通信协议** | `unistackbot.hardware/2` + `MasterBase` / `ProtocolCore` / `NodeSafety` | 新总线与设备协议按工厂插件式扩展，不修改 `RobotSystem` 与控制核心 |
| **执行后端** | 同构硬件状态契约（`feedback_valid` / `feedback_stamp_hi`、`feedback_stamp_lo`） | Mock / MuJoCo / Gazebo / 真机同构切换，上层控制器与算法零感知 |

**设计哲学与五层分工**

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

```mermaid
flowchart TD
  Upper["VLA / RL / 传统控制"] -->|跨进程: RobotClient / ROS 2 Topic & Service| Host["UnifiedController (ROS 2 / ros2_control 生态接入)"]
  Upper -->|进程内: AlgorithmBase + 纯 dlopen| Core["纯 C++ 实时控制核心 (AlgorithmRuntime / ABI v6 / unistackbot_common)"]
  Host <--> Core
  Host <-->|ros2_control 统一接口| HW["ResourceManager"]
  HW --> Sim["仿真后端: Mock / MuJoCo / Gazebo"]
  HW --> Real["RobotSystem (协议中立)"]
  Real --> Bus["零 ROS 硬件栈: Serial / CAN-FD / UDP (支持独立运行)"]
```

## 六仓工作区

[v0.0.2 契约冻结清单](docs/architecture/contract_freeze_v0.0.2.md) · [v0.0.1 历史基线](docs/architecture/contract_freeze_v0.0.1.md) · [发布记录](CHANGELOG.md)

| 仓库 | 包数 | 内容 |
|---|---:|---|
| [unistackbot_common](https://github.com/UniStackBot/unistackbot_common) | 2 | 实时组件和 ABI v6 契约 |
| [unistackbot_interfaces](https://github.com/UniStackBot/unistackbot_interfaces) | 1 | ROS 2 消息与服务 |
| [unistackbot_hardware](https://github.com/UniStackBot/unistackbot_hardware) | 6 | 总线、协议、状态机与三主站 |
| [unistackbot_robots](https://github.com/UniStackBot/unistackbot_robots) | 1 | 五款机器人描述 |
| [UniStackBot](https://github.com/UniStackBot/UniStackBot) | 9 | 控制器、内置算法、整机集成、仿真、启动和验收 |
| [unistackbot_algorithms](https://github.com/UniStackBot/unistackbot_algorithms) | 2 | 运动学与参考求解器，可按需加入 |

[workspace.repos](workspace.repos) 使用公开 HTTPS，维护者配置 GitHub SSH 后可改用 [workspace.ssh.repos](workspace.ssh.repos) 并执行 `vcs import src < workspace.ssh.repos`。两份清单将六仓统一到 `unistackbot_22.04`。完整工作区有 21 个包，核心五仓有 19 个包。主框架目录为 `src/UniStackBot`。已有清单时执行 `vcs import src < workspace.repos && colcon build`，详细步骤见[快速上手](#5-分钟-quickstart)，按仓开发见[多仓指南](docs/guides/multirepo_workspace_guide.md)。

## 环境安装（Ubuntu 22.04 + ROS 2 Humble）

### 1. ROS 2 Humble 基础（小鱼一键安装）

```bash
wget http://fishros.com/install -O fishros && bash fishros
# 菜单 [1] 一键安装ROS → 选 humble + desktop 版 (含 rviz2/robot_state_publisher/xacro)
# 再跑一次 fishros → [3] 一键配置 rosdep (国内源, 免手动 rosdep init/update)
sudo apt install python3-colcon-common-extensions   # colcon 构建
```

### 2. 工作区依赖（rosdep 一把梭，**必跑，不可跳**）

```bash
cd <path-to>/UniStackBot_ws/src/UniStackBot
rosdep install --from-paths . --ignore-src -y -r
```

覆盖 ros2_control 套件（`controller_manager` / `joint_state_broadcaster` 等）、`tf2`、`realtime_tools`、`rosbag2` + `mcap`（录制）、`tinyxml2_vendor`、`interactive_markers`、`xacro` 等全部 ROS 依赖。

> **部署提示**：跳过此步会导致大量**运行时依赖**潜伏到 launch/spawner 才报错（编译通过不代表运行时依赖齐全）：缺 `xacro` 会报 `executable not found on PATH`，缺 `joint_state_broadcaster` 会报 `Loader for controller not found`。跑完确认无 ERROR 再进入构建。

### 3. rosdep 覆盖外的系统包（手动安装）

| 包 | 参考验收版本 | 说明 |
|---|---|---|
| `ros-humble-mujoco-ros2-control` | 0.1.2 | MuJoCo 链宿主，内嵌 MuJoCo 3.12.0；`headless` / `sim_speed_factor` 走 URDF 硬件参数 |
| `ros-humble-gz-ros2-control` | 0.7.21 | Gazebo 链 `ros2_control` 插件 |
| `ros-humble-ros-gz-bridge` / `-interfaces` / `-sim` | — | Gazebo 链桥接/消息/启停套件（`unistackbot_gazebo` 构建必需） |
| `ignition-fortress` | 1.0.3 | Gazebo Sim 发行版（launch/世界 API 按 Fortress 编写） |
| `libnlopt-cxx-dev` | 2.7.1 | TRAC-IK 外部依赖（求解器本体已 vendored 随仓：`unistackbot_algorithm_solvers/trac_ik_solver/vendor/`；开关 `UNISTACKBOT_BUILD_TRAC_IK` 默认 ON） |
| `libeigen3-dev` / `liborocos-kdl-dev` | — | Eigen / KDL（算法库系统头文件） |
| `ros-humble-rmw-cyclonedds-cpp` | 1.3.5 | CycloneDDS RMW（desktop 默认 Fast DDS，不带此包） |
| `ros-humble-ros2controlcli` | — | `ros2 control` CLI（独立 deb，rosdep 不自动安装；缺失会导致 `ros2 control` 报 `invalid choice`） |
| `ros-humble-xacro` / `joint-state-broadcaster` / `joint-trajectory-controller` | — | 防御性纳入手动安装命令，确保运行时不缺 |

**一键安装全部系统依赖（开发机全链版）**：

```bash
sudo apt install ros-humble-mujoco-ros2-control ros-humble-gz-ros2-control \
    ros-humble-ros-gz-bridge ros-humble-ros-gz-interfaces ros-humble-ros-gz-sim \
    ignition-fortress libnlopt-cxx-dev libeigen3-dev liborocos-kdl-dev \
    ros-humble-rmw-cyclonedds-cpp ros-humble-ros2controlcli \
    ros-humble-xacro ros-humble-joint-state-broadcaster ros-humble-joint-trajectory-controller
```

> 上表版本为验收基线，命令不锁 apt 版本串；换源后若行为异常可用 `apt-cache policy <包>` 对照。

### 3b. 板卡部署差异（arm64，如 RK3576 / Jetson）

ROS 2 Humble 官方源完整支持 arm64，上述流程原样适用，仅三处差异：

1. **装机变体**：板端推荐 `ros-base`（RViz 放 PC 端调试）；确认厂商镜像 `sources.list` 含 `universe` 组件（`libnlopt-cxx-dev` 在其中）。
2. **精简依赖与构建**（板端跳过仿真包：`colcon build --packages-skip unistackbot_gazebo unistackbot_mujoco`）：
   ```bash
   sudo apt install libnlopt-cxx-dev libeigen3-dev liborocos-kdl-dev \
       ros-humble-rmw-cyclonedds-cpp ros-humble-ros2controlcli \
       ros-humble-xacro ros-humble-joint-state-broadcaster ros-humble-joint-trajectory-controller
   ```
3. **DDS 与实时调优**：
   - 不要照抄下方单机 `lo` 绑定版 `~/cyclonedds.xml`（否则 PC 端 RViz 看不到板卡）；板端不设 `CYCLONEDDS_URI` 用默认发现，或绑定板卡实际网卡；
   - 在 `/etc/security/limits.conf` 配置 `rtprio 99` 与 `memlock unlimited`（否则 `SCHED_FIFO` 降级、`mlockall` 告警）；
   - big.LITTLE 架构板卡请先查 `/sys/devices/system/cpu/cpu*/cpufreq/cpuinfo_max_freq` 实测定大核，再调整 `cpu_affinity`。

### 4. 可选组件

- **MoveIt 2**（外部可选组件）：`sudo apt install ros-humble-moveit`
- **joint_state_publisher_gui**（纯模型拖动可视化）：`sudo apt install ros-humble-joint-state-publisher-gui`

### 5. DDS：切换 CycloneDDS（全链验证 RMW，勿与 Fast DDS 混跑）

```bash
# ① 写入 ~/.bashrc
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$HOME/cyclonedds.xml

# ② 开发机单机版 ~/cyclonedds.xml（绑定 lo + 单播 Peers 兜底）
cat > ~/cyclonedds.xml <<'EOF'
<?xml version="1.0" encoding="UTF-8" ?>
<CycloneDDS xmlns="https://cdds.io/config"
            xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance"
            xsi:schemaLocation="https://cdds.io/config https://raw.githubusercontent.com/eclipse-cyclonedds/master/etc/cyclonedds.xsd">
  <Domain id="any">
    <General>
      <Interfaces>
        <NetworkInterface name="lo" />
      </Interfaces>
      <AllowMulticast>true</AllowMulticast>
      <MaxMessageSize>65500B</MaxMessageSize>
    </General>
    <Discovery>
      <Peers>
        <Peer address="127.0.0.1" />
      </Peers>
    </Discovery>
  </Domain>
</CycloneDDS>
EOF

# ③ 开启 lo 组播标志（重启后会重置，已并入 test/bench/rt_tune_boot.sh）
sudo ip link set lo multicast on
```

## 5 分钟 Quickstart

安装上面的依赖和 `python3-vcstool`，默认使用 HTTPS 匿名读取公开仓库。六仓分支发布后，可在空工作区导入[真实清单](workspace.repos)。已有六个源码目录时跳过下载和导入，直接运行 `colcon build`。

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/robot_ws/src
cd ~/robot_ws
curl -fsSL https://raw.githubusercontent.com/UniStackBot/UniStackBot/unistackbot_22.04/workspace.repos -o workspace.repos
vcs import src < workspace.repos && colcon build
source install/setup.bash
ros2 launch unistackbot_bringup robot.launch.py robot:=piper backend:=mock
```

若只需核心五仓，在新工作区使用 `colcon build --packages-ignore unistackbot_algorithm unistackbot_algorithm_solvers`。下文的 `test/`、`templates/` 等源码路径相对于 `src/UniStackBot`，`install/setup.bash` 相对于工作区根目录。

在第二个终端进入同一目录并加载安装环境。下面的目标依次控制六个转动关节（rad）和夹爪（m）。

```bash
source install/setup.bash
ros2 run unistackbot_demo demo_host_client.py piper_controller stream \
  joint1=0.18 joint2=0.18 joint3=-0.18 joint4=0.14 joint5=0.13 joint6=0.14 gripper=0.04
ros2 run unistackbot_demo demo_host_client.py piper_controller state
ros2 run unistackbot_demo demo_host_client.py piper_controller stop
ros2 run unistackbot_demo demo_host_client.py piper_controller recover
```

保持 Piper mock 运行并等待关节静止，在第二个终端执行连续弧度往返。程序读取位置资源、单位与限位，米制夹爪保持起点。外部模式直推示例见[三种客户端用法](unistackbot_demo/README.md)。

```bash
ros2 run unistackbot_demo demo_joint_stream.py --controller piper_controller --cmd-type joint_servo --hz 50 --duration 4.0 --amplitude 0.15
```

停止第一个 launch，改用 `backend:=mujoco` 即可在物理仿真中复用上述命令。自动验收脚本各自启动和关闭测试实例；先退出手工启动的实例，再运行：

```bash
bash test/e2e/verify_host_sim2real.sh
bash test/e2e/verify_host_morphology_switch.sh
```

第一条验证双后端跟踪、制动及模拟失鲜恢复。第二条验证左右臂独立运动、双向热切、接口所有权与交接处的位置连续性。真机入口需要已标定的 RobotSystem 配方。见[后端切换指南](docs/guides/sim2real_backend_guide.md)。

### R1 Pro 轮式双臂

启动四个宿主，分别控制左臂、右臂、躯干和底盘。

```bash
ros2 launch unistackbot_bringup robot.launch.py robot:=r1_pro backend:=mock mode:=split
```

切换为 `mode:=single` 后，`whole_body_controller` 通过一个话题接收 21 个位置和 3 个轮速参考。
停止当前实例后，运行 `bash test/e2e/verify_r1_pro_multimorphology.sh`，检查 mock 混合急停、
双向热切、MCAP 自动录制、MuJoCo 闭环和 Gazebo 模型展开。

### Unitree G1 双足人形

默认 `mode:=single` 由 `whole_body_controller` 控制 29 轴。启动 mock 后，在另一个已加载工作区的终端运行关节流。

```bash
ros2 launch unistackbot_bringup robot.launch.py robot:=g1 backend:=mock
# 终端 B
ros2 run unistackbot_demo demo_joint_stream.py --controller whole_body_controller --cmd-type joint_servo --hz 50 --duration 4 --amplitude 0.12
```

重启时加 `mode:=split` 分别控制双腿、腰和双臂。切换为 `backend:=mujoco` 使用[固定骨盆台架](https://github.com/UniStackBot/unistackbot_robots/blob/unistackbot_22.04/unistackbot_description/humanoids/g1/README.md)。停止实例后，运行 `bash test/e2e/verify_g1_humanoid.sh` 验证热切、急停和物理跟踪。

### 选择算法接入方式

进程内算法继承 [AlgorithmBase](docs/guides/writing_control_algorithm_plugin.md)，用 `UNISTACKBOT_EXPORT_ALGORITHM` 导出。UnifiedController 按名字或共享库绝对路径加载。内置适配器和准入工具支持零 ROS 独立构建。

跨进程客户端可直接导入 [RobotClient](unistackbot_demo/README.md)。先启动 Piper mock 内部模式，在加载同一工作区的 Python 终端运行。

```python
from unistackbot_demo import RobotClient
with RobotClient("piper_controller") as robot:
    state = robot.wait_ready(timeout_s=10)
    print(state.positions)
    robot.send_positions({"joint1": 0.1})
```

### 外部算法接入

在第一个终端启动外部宿主，在第二个终端运行闭环示例。示例读取实测位置，连续发送直通参考，跟踪到位后退出。

```bash
ros2 launch unistackbot_bringup robot.launch.py robot:=piper backend:=mock algorithm_mode:=external state_publish_rate_hz:=200
# 第二个终端，先 source install/setup.bash
ros2 run unistackbot_demo demo_external_algorithm.py --controller piper_external_controller --target 0.15
```

| 接口 | 行为 |
|---|---|
| `/<controller>/state` | `observation_values` 与名称、有效位和时间戳按绑定行对齐，发布频率默认 50 Hz，最高 500 Hz |
| `/<controller>/command` | 外部适配器受理 `cmd_type=12` 及命名 `direct_refs`。断流默认 0.25 秒后保持最后位置参考，速度、力矩参考归零 |
| `/<controller>/submit_command` | 事务请求须携带身份、单调时间戳及有效期 |
| `/<controller>/emergency_stop` 服务 | `enable=true` 触发逐资源急停，保持驱动使能。手臂默认在下一控制周期锁定实测位 |
| `/robot/emergency_stop` 话题 | `true` 触发各订阅宿主急停，`false` 不解闩 |

锁存期间宿主拒收全部控制命令（原因码 13）。确认现场允许恢复后，逐宿主调用 `emergency_stop(enable=false)`，再调用 `recover`。只有恢复成功后才能发送新目标。详见[急停与恢复](docs/architecture/interfaces/external_ros_api.md#急停与恢复)。

`bash test/e2e/verify_unified_access.sh` 可复测外部断流、急停恢复和 Piper 内外宿主的双向热切。`bash test/e2e/verify_real_estop_loopback.sh` 使用本机 UDP 模拟板检查六轴使能位及停位。

## 包导航

六仓共提供 21 个通用包，核心五仓为 19 个包。下表使用完整包名；硬件和仿真目录分别容纳多个包。

| 包 | 职责 |
|---|---|
| `unistackbot_common` | 零 ROS 的 C++17 实时基础设施，包括无锁队列、异步日志、实时统计、滤波和轨迹整形 |
| `unistackbot_interface` | ROS 消息、服务及共享数据类型 |
| `unistackbot_contract` | 零 ROS 的 ABI v6 契约和冗余偏好类型 |
| `unistackbot_builtin_plugins` | 内置关节位置和外部参考适配器 |
| `unistackbot_algorithm` | 可选运动学接口和 FK 库 |
| `unistackbot_algorithm_solvers` | IK 与全身求解器参考实现 |
| `unistackbot_controller` | UnifiedController、零 ROS AlgorithmRuntime、末端反馈广播与插件准入 |
| `unistackbot_description` | 机型 URDF、网格、MJCF |
| `unistackbot_bringup` | 启动、机型装配、诊断，Mock / Real 使用 `unistackbot_control_node` |
| `unistackbot_robot_system` | 真机 ros2_control 硬件插件、总线装配 |
| `unistackbot_bus` | 总线主站接口及工厂 |
| `unistackbot_protocol` | 帧编解码 |
| `unistackbot_statemachine` | 设备状态与命令门控 |
| `unistackbot_serial` | 串口主站 |
| `unistackbot_canfd` | SocketCAN 主站 |
| `unistackbot_udp_board` | 聚合板 UDP 主站 |
| `unistackbot_sim_control` | 运动学后端与仿真服务 |
| `unistackbot_mujoco` | MuJoCo 集成 |
| `unistackbot_gazebo` | Gazebo 集成 |
| `unistackbot_demo` | 单次命令、连续弧度流与外部闭环示例 |
| `unistackbot_tool` | MCAP 录制与数据分析工具 |

[跨仓配置手册](docs/guides/controller_config_guide.md)说明各层参数及生效范围。总线、RobotSystem 参数与软限位统一由[硬件仓](https://github.com/UniStackBot/unistackbot_hardware/tree/unistackbot_22.04/bus/config/robots)按机型维护。运行 `ros2 run unistackbot_bringup dump_robot_config.py --robot piper` 可在启动前核验资源、限位与配置来源。

[机器人仓](https://github.com/UniStackBot/unistackbot_robots/tree/unistackbot_22.04/unistackbot_description/robots)的五款机型（`piper`、`xarm7`、`xarm7_dual`、`r1_pro`、`g1`）各自维护一份 `robots/<robot>/robot.yaml`。仓外产品可用 `ros2 launch unistackbot_bringup robot.launch.py config:=/path/to/robot.yaml` 加载自有模型与宿主配置。完整字段、QoS、错误码及可运行的配置示例见[对外 ROS 接口手册](docs/architecture/interfaces/external_ros_api.md)。

## 开发文档

独立开发算法可从[仓外插件模板](templates/external_algorithm_plugin/README.md)开始。参见[多仓装配与隔离验收](docs/guides/multirepo_workspace_guide.md)。

- [外部开发者上手手册](docs/guides/getting_started.md) · [测试脚本索引](test/README.md)。退出控制实例后运行 `bash test/run_all.sh` 串行验收。

- 实现、测试并加载算法插件，见[算法插件实战指南](docs/guides/writing_control_algorithm_plugin.md)。
- 切换后端、注入失鲜、交接双臂及录制 MCAP，见[Sim-to-Real 指南](docs/guides/sim2real_backend_guide.md)。
- 独立使用实时组件，见[纯 CMake 组件库](https://github.com/UniStackBot/unistackbot_common/blob/unistackbot_22.04/unistackbot_common/README.md)。更多机型接入和硬件资料见[文档索引](docs/README.md)。

## 常见问题

- **臂不动 / `Controller already loaded`**：残留进程冲突，先单独执行 `ros2 run unistackbot_bringup chain_clean.sh` 清场后重启；同一时间只跑一套控制栈。
- **`Failed to find a free participant index`**：杀链后立即起链所致——清进程等待租约释放再起，并确认 `lo` 已开启 `MULTICAST`（`sudo ip link set lo multicast on`，或运行 `sudo bash test/bench/rt_tune_boot.sh`）。

## 许可证

见 [LICENSE](LICENSE)。Unitree G1 资产另附 [BSD-3-Clause 许可](https://github.com/UniStackBot/unistackbot_robots/blob/unistackbot_22.04/unistackbot_description/humanoids/g1/LICENSE)。
