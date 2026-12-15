# Codex P23 任务单：跨仓四层声明式配置体系、硬安全门禁与权威字段说明文档

> 目标工作区：`/home/work/project/git_project/UniStackBot/src/`（涉及 3 个仓库：`unistackbot_hardware`、`unistackbot_robots`、`UniStackBot`，分支统一为 `unistackbot_22.04`）
> 协作纪律：仅本地分仓提交，**严禁在任何仓库执行 `git push`**；**零改动 C++ 运行时与硬件业务逻辑**；其余 3 仓（`unistackbot_common`、`unistackbot_interfaces`、`unistackbot_algorithms`）保持 **0 diff**。

---

## 一、背景与已拍板架构

当前 4 款内置机型（`piper`、`stationlite`、`r1_pro`、`g1`）共堆积了 26 份 YAML / 2,729 行配置（其中 G1 单机就有 9 文件 / 1,139 行），且仍住在主框架仓 `UniStackBot/unistackbot_bringup/config/robots/` 中，存在平行数组重复手写、关节限位抄 6 遍、跨仓归属不清等痛点。

本轮按用户全部拍板意见，落地 **“四份正交跨仓配置 + 可选现场 `overlay` + 声明式配置编译器（`unistackbot.robot/2`）”** 体系，并配套完整的**配置总览与逐字段字典手册**：

| 层级 | 配置文件 | 所属仓库 | 权威内容与生效边界 |
|---|---|---|---|
| **① 机器人本体与拓扑** | `robots/<robot>/robot.yaml` | `unistackbot_robots`（或任意注册 `unistackbot_robots` 资源的外部产品仓） | URDF/MJCF 入口、`groups` 分组、`defaults`（默认通道/观测/急停策略）、`resource_overrides`、`sensors`、`controllers`、`modes`、`default_mode` 与跨仓 `package://` 引用 |
| **② 硬件与安全软限位** | `bus/config/templates/{canfd,serial,udp_board}.yaml`（模板）<br>`robots/<robot>/hardware/<profile>.yaml`（机型/单机） | `unistackbot_hardware`（模板）<br>`unistackbot_robots` / 产品仓（机型） | **`limits` 节全后端生效（Sim2Real 同构，且仅允许相对 URDF 收紧，禁超机械硬限位）**；`bus` / `robot_system` / `xacro_args` 仅 `backend:=real` 生效（**严禁引入 C++ 未消费的假字段如 `zero_offsets`**） |
| **③ 算法私有配置** | `<algo_pkg>/config/<profile>.yaml`（如 `unistackbot_builtin_plugins/config/{joint_position_default,external_default}.yaml`） | 各独立算法仓 | 纯算法参数（OTG a/j、外部看门狗超时、默认单拍步长、MPC 权重等）+ 显式 `limits_injection`（默认 `none` 对第三方算法零污染；内置适配器声明 `joint_position_v1` / `external_adapter_v1` 自动注入限位） |
| **④ 框架运行时预设** | `unistackbot_bringup/config/runtime/{default,inline_rt,debug_flight}.yaml` | `UniStackBot`（主框架仓，**彻底 0 机型配置**） | `update_rate_hz`、`state_publish_rate_hz`、`stream_default_ttl_ms`、`estop_topic`、`health_source_mode`、`execution_mode` / `inline_rt_*`、`flight_recorder.{enabled,capacity,post_trigger_frames,output_dir,lock_memory}`、`supervisor.{enabled,publish_hz,host_timeout_s,joint_state_timeout_s}` |
| **⑤ 现场差量覆盖（可选）** | `overlay:=/path/to/site.yaml` + CLI 参数 | 机台本地 / 部署仓 | 最高优先级深合并覆盖（不改仓库文件即可开黑匣子、降速测试、换硬件 profile） |

---

## 二、红线与硬约束

1. **零 C++ 业务改动**：严禁修改 `unistackbot_common`、`unistackbot_interfaces`、`unistackbot_algorithms`（3 仓 0 diff），严禁修改 `unistackbot_hardware` 的 C++ 源码、`unistackbot_controller`、`unistackbot_robot_system`、`unistackbot_sim_control`、`unistackbot_builtin_plugins` 的 C++ 源码（仅允许 `bus/CMakeLists.txt` 与 `unistackbot_builtin_plugins/CMakeLists.txt` 新增 `install(DIRECTORY config DESTINATION share/${PROJECT_NAME})` 安装纯 YAML 配置）。
2. **向后兼容 `schema: unistackbot.robot/1`**：`robot_config.py` 必须完整保留对旧版 `unistackbot.robot/1`（如 `test/fixtures/real_udp_loopback/robot.yaml`、`templates/external_algorithm_plugin/test/robot.yaml` 及仓外既有配置）的支持，零破坏。
3. **硬安全门禁（Fail-Fast）**：
   - 软限位 `hardware.limits` 对非 `continuous` 关节**只允许收紧**（`hw.min >= urdf.lower` 且 `hw.max <= urdf.upper`），超界直接报错拒启（除非显式写 `allow_exceed_urdf: true`，默认 `false`）；
   - URDF 中缺失有效 `lower`/`upper`（非 `continuous` 关节）或缺失 `velocity > 0` 且 `hardware.limits` 未补齐时，直接报错拒启，绝不静默填默认值；
   - `inline_rt` 多活跃控制器预算总和 `<= 50%` 周期校验继续生效。
4. **单源 `xacro` 展开**：`robot.launch.py` 全程只调用一次 `xacro` 得到最终 `urdf_xml` 字符串，同一份 XML 同时用于 `robot_state_publisher` 和 `robot_config.py` 限位提取；`backend:=gz` 通过新增的可选 xacro 参数 `controllers_file` 直接接收编译生成的临时 `controllers.yaml`，不再依赖任何静态手写 `controllers.yaml`。
5. **既有红线守恒**：硬件 6 包 + `RobotSystem` 编译 **0 B 告警**；全 6 仓 `CMakeLists.txt` 跨包 `../` = **0**；`package.xml` `TODO` = **0**；`UniStackBot/README.md` 受保护三章节原文完整保留；全 6 仓 Markdown 相对路径链接 **BROKEN = 0、越界 = 0**；`UniStackBot/unistackbot_bringup/config/robots/` 彻底清零（主仓 0 机型配置）。

---

## 三、详细执行任务

### 任务 1：`unistackbot_hardware` 仓新增通用总线配置模板

1. 在 `/home/work/project/git_project/UniStackBot/src/unistackbot_hardware/bus/config/templates/` 新增 3 份最小标准总线配置模板（与 `RobotSystem` / 硬件主站真实参数逐字对齐，无虚构字段）：
   - `canfd.yaml`（`schema: unistackbot.hardware/1`，声明 `bus.type: canfd`、`robot_system.export_bus_state`、`robot_system.disabled_hold_policy`、`xacro_args` 示例）
   - `serial.yaml`（`bus.type: serial`）
   - `udp_board.yaml`（`bus.type: udp`）
2. 在 `unistackbot_hardware/bus/CMakeLists.txt` 新增一行 `install(DIRECTORY config DESTINATION share/${PROJECT_NAME})`（纯 CMake，不引入任何 `ament_cmake` 与编译告警），并在 `unistackbot_hardware/README.md` 补充总线配置模板说明与链接。

### 任务 2：`unistackbot_robots` 仓承接 4 款精简声明式机型配置与跨仓自动发现

1. 在 `/home/work/project/git_project/UniStackBot/src/unistackbot_robots/unistackbot_description/robots/` 下为 4 款公开机型落地精简 `unistackbot.robot/2` 配置：
   - `robots/piper/{robot.yaml, hardware/default.yaml}`（7 轴：6 弧度臂 + `gripper` 米制夹爪；`hardware/default.yaml` 仅按需补齐收紧限速/单拍步长例外）
   - `robots/stationlite/{robot.yaml, hardware/default.yaml}`（12 轴双臂，`single` / `split` 模式）
   - `robots/r1_pro/{robot.yaml, hardware/default.yaml}`（24 轴混通道：双臂 14 + 躯干 4 + 3 转向位置 + 3 驱动轮 `velocity` + `zero_velocity` 急停；`algorithms.internal` 展示 `default` + `by_controller` 混用 `joint_position_adapter` 与 `external_algorithm_adapter`；`hardware/default.yaml` 为 3 个连续驱动轮声明 `max_velocity: 30.0`）
   - `robots/g1/{robot.yaml, hardware/default.yaml}`（29 轴双足人形，5 域 `groups` + 6 控制器 + `single`/`split` 模式，从原 1,139 行瘦身至 < 100 行！）
2. 在 `unistackbot_description/CMakeLists.txt` 中：
   - 安装 `robots/` 目录至 `share/${PROJECT_NAME}`；
   - 注册跨仓发现资源标记 `ament_index_register_resource("unistackbot_robots")`（内容列明本包提供的 `robots/<name>/robot.yaml` 或由发现器扫描所有注册该资源的包的 `share/<pkg>/robots/*/robot.yaml`），使任意外部产品仓遵循同一约定即可被 `robot:=<name>` 自动发现。
3. 更新 4 份 `*.ros2_control.xacro`（`piper_ros2_control.xacro`、`stationlite_ros2_control.xacro`、`r1_pro.ros2_control.xacro`、`g1.ros2_control.xacro`）：
   - 为 `<gazebo>` 插件块增加可选 xacro 参数 `controllers_file:=''`（当 `controllers_file` 非空时 `<parameters>${controllers_file}</parameters>`，为空时给出清晰占位或保持 `xacro` 独立展开退出码 0），同步验证 `unistackbot_robots/.github/workflows/ci.yml` 的 12 次三后端展开无需再跨仓去抓已删除的 `unistackbot_bringup/config/robots/`！
4. 同步更新 `unistackbot_robots/README.md` 与 `unistackbot_description/README.md`。

### 任务 3：`UniStackBot` 仓实现声明式配置编译器、`dump_robot_config.py` 与框架运行时预设

1. **内置算法预设（`unistackbot_builtin_plugins`）**：
   - 新增 `unistackbot_builtin_plugins/config/joint_position_default.yaml`（`schema: unistackbot.algorithm_profile/1`、`algorithm: joint_position_adapter`、`limits_injection: joint_position_v1`、`params.otg`）；
   - 新增 `unistackbot_builtin_plugins/config/external_default.yaml`（`schema: unistackbot.algorithm_profile/1`、`algorithm: external_algorithm_adapter`、`limits_injection: external_adapter_v1`、`params: {cmd_timeout_s: 0.25, default_max_step_delta: 0.002}`）；
   - 在 `unistackbot_builtin_plugins/CMakeLists.txt` 新增 `install(DIRECTORY config DESTINATION share/${PROJECT_NAME})`（保持 100% 纯 CMake）。
2. **框架运行时预设（`unistackbot_bringup/config/runtime/`）**：
   - 新增 `default.yaml`（500 Hz、`async_worker`、50 Hz 遥测、`stream_default_ttl_ms: 500`、黑匣子关闭、`supervisor.enabled: false`）；
   - 新增 `inline_rt.yaml`（继承或声明 `execution_mode: inline_rt`、`inline_rt_overrun_policy: latch_hold`、`inline_rt_max_consecutive_overruns: 3`、自动 50% 预算）；
   - 新增 `debug_flight.yaml`（开启 `flight_recorder`：`capacity: 2048`、`post_trigger_frames: 150` + 开启 `supervisor`）。
   - **彻底删除** `unistackbot_bringup/config/robots/` 下全部 4 款机型旧配置（主仓 0 机型配置！）。
3. **升级 `unistackbot_bringup/unistackbot_bringup/robot_config.py`（配置编译器核心）**：
   - **3 级 `package://<pkg>/<rel>` 解析器**（同时支持 `ament_cmake` 包和纯 CMake 包如 `unistackbot_builtin_plugins` / `unistackbot_bus`）：
     1. `ament_index_python` `get_package_share_directory(<pkg>)`；
     2. 扫描 `COLCON_PREFIX_PATH` / `CMAKE_PREFIX_PATH` / `AMENT_PREFIX_PATH` 下的 `<prefix>/share/<pkg>`；
     3. 同工作区源码目录回退（如 `<ws>/src/*/<pkg>` 与 `<ws>/src/<pkg>`）。
   - **跨仓机器人自动发现 `discover_robots()`**：扫描 `ament_index` 注册了 `unistackbot_robots` 资源的全部包（并支持源码工作区回退扫描 `unistackbot_robots/unistackbot_description/robots/`），重名机型直接报错，支持 `robot:=<name>` 零路径启动与 `config:=/abs/path/to/robot.yaml` 任意外部路径启动。
   - **`schema: unistackbot.robot/2` 完整编译能力**：
     - 解析 `groups`、`defaults`、`resource_overrides`、`sensors`（含 `optional`、`unit`、`interfaces`）、`controllers`（含 `groups`、`observe_sensors`、可选 `algorithm_config`、可选 `dt_s` 覆盖）、`modes`（只写 `active`，其余控制器自动归 `inactive`）、`runtime.default_mode`；
     - 支持 `extends`（用于 `hardware/*.yaml` 继承 `package://unistackbot_bus/config/templates/<bus>.yaml` 或 `sn_001.yaml` 继承 `default.yaml`）；
     - 支持 `profiles.algorithms.<name>` 既可是单文件 URI，也可是 `{ default: <uri>, by_controller: { <ctrl>: <uri> } }`；
     - 从传入的已展开 `urdf_xml`（若未传则按需调用 `xacro` 展开一次）解析全部非 fixed 关节的 `type`（`revolute`→`rad`、`prismatic`→`metre`、`continuous`→`rad`）、`lower`、`upper`、`velocity`、`effort`；
     - 实施**硬安全限位门禁**：合并 `hardware.limits`（全后端生效），非 `continuous` 关节严禁放宽超 URDF `[lower, upper]`（除非 `allow_exceed_urdf: true`），缺失有效位置限位或 `max_velocity <= 0` 时 Fail-Fast 报错；
     - 按每个控制器所选算法配置的 `limits_injection` 策略生成最终私有 YAML（`none` 原样透传不污染第三方 YAML；`joint_position_v1` / `external_adapter_v1` 自动合成仅含该控制器所认领关节的限位 YAML 到编译产物字典，供落盘临时目录）；
     - 自动推导 `dt_s = 1.0 / update_rate_hz`（除非控制器显式覆写），透传 `stream_default_ttl_ms`、`health_source_mode`、`execution_mode`/`inline_rt_*`、`flight_recorder.{enabled,capacity,post_trigger_frames,output_dir,lock_memory}`、`supervisor.{enabled,publish_hz,host_timeout_s,joint_state_timeout_s}`；
     - 完整合并链：`URDF` → `runtime preset` → `robot.yaml` → `algorithm profile` → `hardware profile`（`limits` 全后端、`xacro_args` 仅 `real`）→ `overlay` → `CLI 参数`，并记录全部 `loaded_files` 溯源清单。
   - **完整保留 `schema: unistackbot.robot/1` 兼容路径**，零破坏既有 v1 夹具与外部配置。
4. **更新 `unistackbot_bringup/launch/robot.launch.py` 与新增 `dump_robot_config.py`**：
   - `robot.launch.py`：
     - 新增启动参数：`runtime_profile`（默认空，使用 `robot.yaml` 声明的默认 runtime）、`algorithm_profile`（与现有 `algorithm_mode` 互通兼容，不破坏既有 CLI 与 E2E）、`hardware_profile`（默认 `default`）、`overlay`（默认空）；`mode` 默认空时回退 `robot.yaml` 的 `runtime.default_mode` 再回退 `single`；
     - 单次展开 `xacro`（`backend:=real` 时透传 `hardware.xacro_args`；`backend:=gz` 时透传编译出的临时 `controllers_file`），将同一份 `urdf_xml` 同时用于 `robot_state_publisher` 与 `robot_config.py`；
     - 将 `supervisor` 的 `publish_hz` / `host_timeout_s` / `joint_state_timeout_s` 参数透传给 `supervisor_node`（若配置中声明）。
   - 新增可执行工具 `unistackbot_bringup/scripts/dump_robot_config.py`（安装至 `lib/unistackbot_bringup`）：
     - 用法：`ros2 run unistackbot_bringup dump_robot_config.py --robot g1 [--mode split] [--backend mock] [--runtime-profile inline_rt] [--algorithm-profile external] [--hardware-profile default] [--overlay /path/to/x.yaml] [--format yaml|json]`；
     - 输出：① 按合并顺序实际加载的全部文件路径；② 展开后的完整 `controllers.yaml`；③ 各控制器生成的私有算法 YAML 摘要与预算/限位校验结论。
5. **升级 `unistackbot_bringup/test/test_robot_config.py` 与 E2E 适配**：
   - 覆盖全部新能力：v2 四机型加载与跨仓自动发现、3 级 `package://` 纯 CMake 解析、URDF 单源限位提取与五源对账、`hardware.limits` 超硬限位拒启、缺失 `max_velocity` 拒启、`allow_exceed_urdf: true` 显式放行、`default`+`by_controller` 混算法、`limits_injection: none` 对第三方 YAML 零污染、`dt_s` 自动推导、`stream_default_ttl_ms` 与 `supervisor` 详细参数透传、`overlay` 覆盖、v1 向后兼容、以及 `dump_robot_config.py` 输出校验；
   - 检查 `test/e2e/` 中若有任何脚本直接读写旧 `unistackbot_bringup/config/robots/` 路径（例如 `verify_flight_recorder.sh` / `verify_inline_rt.sh` / `verify_r1_pro_multimorphology.sh` / `verify_g1_humanoid.sh`），改为通过 `overlay:=` 或新 `unistackbot_robots` 路径适配（**利用 `overlay:=` 可让黑匣子和 `inline_rt` 验收脚本更加简洁干净！**）。

### 任务 4：编写权威配置说明文档（逐文件、逐字段完整字典）

1. **全面重写 `UniStackBot/docs/guides/controller_config_guide.md`**，打造面向外部开发者与多团队协作的**权威配置参考手册**，必须包含：
   - **① 配置全景与多仓归属图**：清晰列出 4 类基础配置 + 现场 `overlay` 分别归属哪个仓库、谁维护、能写什么、**严禁写什么**；
   - **② 完整叠加合并优先级图**：URDF → `runtime` → `robot.yaml` → `algorithm_profile` → `hardware` → `overlay` → CLI；
   - **③ 逐 Schema 完整字段字典（每字段含：字段路径 / 类型 / 必填与默认值 / 校验门禁规则 / 对应 C++ 消费者）**：
     - `schema: unistackbot.robot/2` 全字段表（含 `groups`、`defaults`、`resource_overrides`、`sensors`、`controllers`、`modes`、`profiles`、`runtime.default_mode`）
     - `schema: unistackbot.hardware/1` 全字段表（含 `extends`、`limits` 全后端收紧门禁、`bus`、`robot_system`、`xacro_args`）
     - `schema: unistackbot.algorithm_profile/1` 全字段表（含 `algorithm`、`limits_injection` 三档策略、`params`）
     - `schema: unistackbot.runtime/1` 全字段表（含 `update_rate_hz`、`state_publish_rate_hz`、`stream_default_ttl_ms`、`estop_topic`、`health_source_mode`、`execution_mode`、`inline_rt_*`、`flight_recorder.*`、`supervisor.*`）
     - `overlay` 差量覆盖写法与 `schema: unistackbot.robot/1` 兼容说明；
   - **④ 4 个可直接复制的实战配方**：接入新机器人并注册自动发现、混形态挂载第三方 `AlgorithmBase` `.so`（`limits_injection: none`）、台架安全 `overlay.yaml`、以及 `dump_robot_config.py` 排障审计。
2. **同步更新全仓引用与入口文档**（保持 `UniStackBot/README.md` 受保护三章节原文不变、全 6 仓 Markdown 断链 = 0）：
   - `UniStackBot/README.md`、`UniStackBot/CLAUDE.md`、`UniStackBot/docs/README.md`
   - `UniStackBot/docs/guides/getting_started.md`、`docs/guides/robot_import_sop.md`、`docs/guides/multirepo_workspace_guide.md`、`docs/architecture/interfaces/external_ros_api.md`
   - `UniStackBot/unistackbot_bringup/README.md`、`unistackbot_robots/README.md`、`unistackbot_hardware/README.md`
   - 同步更新 `unistackbot_robots/.github/workflows/ci.yml` 与 `UniStackBot/.github/workflows/ci.yml`（如有路径变化，验证 YAML 合法）
   - 纳入本任务单 `docs/architecture/plans/codex_p23_cross_repo_declarative_config_task.md`，并在 `docs/architecture/plans/README.md` 保持 P22 `已通过审核`、将 P23 标为 `（待独立审核）`。

---

## 四、验收标准（全部实测并保留证据）

### 4.1 静态红线与零破坏复核
1. 仅 `unistackbot_hardware`、`unistackbot_robots`、`UniStackBot` 3 仓有提交；`unistackbot_common`、`unistackbot_interfaces`、`unistackbot_algorithms` 保持 **0 diff**；
2. 硬件 6 包与 `RobotSystem`、`UnifiedController`、`AlgorithmRuntime`、`unistackbot_builtin_plugins` 的 C++ 源码 **0 diff**；
3. `UniStackBot/unistackbot_bringup/config/robots/` 目录不存在（主仓 0 机型配置）；
4. `unistackbot_robots/unistackbot_description/robots/{piper,stationlite,r1_pro,g1}/robot.yaml` 均为 `schema: unistackbot.robot/2`，4 款机型配置总行数相比原 2,729 行显著下降（目标下降 > 75%）；
5. `unistackbot_hardware/` 保持 0 `ament_cmake`；全 6 仓 `CMakeLists.txt` 跨包 `../` = **0**；`package.xml` `TODO` = **0**；6 份 CI YAML 合法；全 6 仓 Markdown 相对路径链接 **BROKEN = 0、越界 = 0**；`UniStackBot/README.md` 受保护三章节 5,551 字节一致。

### 4.2 零 ROS 构建与双档工作区构建验收
1. **清空 ROS 环境（`env -i`）**：纯 CMake 编译安装 `unistackbot_common` + `unistackbot_contract` + `unistackbot_hardware`（6 包，确认 `share/unistackbot_bus/config/templates/` 已安装）+ `unistackbot_builtin_plugins`（确认 `share/unistackbot_builtin_plugins/config/` 已安装），全部 0 告警通过；
2. **档位 A（核心 5 仓，20 包，`--packages-ignore unistackbot_algorithm unistackbot_algorithm_solvers`）**：构建至 `/tmp/unistackbot_p23_core5`，退出码 0，硬件 6 包 + `RobotSystem` 共 7 份 `stderr.log` 全为 **0 B**；
3. **档位 B（完整 6 仓，22 包）**：构建至 `/tmp/unistackbot_p23_all6`，退出码 0，硬件 6 包 + `RobotSystem` 共 7 份 `stderr.log` 全为 **0 B**。

### 4.3 功能单测、审计工具与 10/10 全量 E2E 回归
1. `robot_config` 单测全部通过（覆盖 v2 四机型、跨仓发现、软限位收紧/超界拒启、缺速拒启、混算法 `by_controller`、`limits_injection: none`、v1 兼容、`overlay`、`runtime_profile`）；
2. `test_robot_client.py`（8/8）与核心 CTest 全通；
3. 实测 `ros2 run unistackbot_bringup dump_robot_config.py` 对 `piper`、`stationlite`、`r1_pro`、`g1`（含 `mode:=split`、`runtime_profile:=inline_rt`、`overlay:=`）正常输出完整文件溯源与展开结果；
4. 实测 4 款机型三后端（`mock`/`mujoco`/`gz`）`xacro` 展开全部退出码 0（共 12 次展开，含 `controllers_file` 透传验证）；
5. 实测 CycloneDDS 下 `bash /home/work/project/git_project/UniStackBot/src/UniStackBot/test/run_all.sh`：**10 PASS / 0 FAIL**（覆盖 `piper`/`stationlite`/`r1_pro`/`g1`/UDP 环回 v1 兼容/黑匣子/`supervisor`/`inline_rt`）！

---

## 五、提交要求

1. 分别在 `unistackbot_hardware`、`unistackbot_robots`、`UniStackBot` 的 **`unistackbot_22.04`** 分支落盘干净本地提交：
   - `unistackbot_hardware`：`feat(bus): 新增通用总线配置模板并安装至 share 目录`
   - `unistackbot_robots`：`feat(robots): 迁移四款机型至声明式 robot/2 配置并注册跨仓发现`
   - `UniStackBot`（建议 2 笔）：
     - `feat(bringup): 落地声明式配置编译器 robot/2、跨仓发现与 dump_robot_config 工具`
     - `docs(config): 补齐跨仓四层配置权威字段手册并同步全仓文档与验收`
2. 确认全部 6 仓 `git status --short` 为空、`git fsck --full` 通过、**严禁执行 `git push`**；
3. 保留 `/tmp/unistackbot_p23_*` 验收日志供独立审核，并在执行报告中给出 3 仓最新 Commit SHA 与手动推送命令。
