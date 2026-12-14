# Codex P22 任务单：外部算法极简接入（`AlgorithmBase`、纯 `dlopen` 插件导出与 Python `RobotClient`）

> 目标工作区：`/home/work/project/git_project/UniStackBot/src/`（涉及 2 个仓库：`unistackbot_common`、`UniStackBot`，分支统一为 `unistackbot_22.04`）
> 协作纪律：仅本地分仓提交，**严禁在任何仓库执行 `git push`**；**零改动底层 ABI v5 二进制布局、零改动 `.msg`/`.srv` 字段与硬件层**。

---

## 一、背景与用户拍板决议

UniStackBot 的外部算法只分两类：**内部算法（CM 进程/环内 C++ 控制律）** 与 **外部算法（跨进程 Python/C++/VLA/RL 策略）**。本轮围绕“把两类算法的接入样板代码砍掉 80%”落地三项已拍板设计：

1. **内部算法导出机制彻底切至纯 C 符号 + `dlopen`（不留 `pluginlib` 双轨）**：
   - 借鉴 `mc_rtc` 的 `CONTROLLER_CONSTRUCTOR`，在 `unistackbot_contract` 新增 `plugin_export.hpp`（提供 `UNISTACKBOT_EXPORT_ALGORITHM` 与多插件 `UNISTACKBOT_EXPORT_ALGORITHMS` 宏）；
   - `UnifiedController` 与 `qualify_algorithm_plugin` 彻底切换为纯 `dlopen` 加载器（支持按插件名自动扫描目录或直接填 `.so` 路径），**消灭算法插件侧全部 `plugin.xml` 与 `pluginlib` 依赖**；
   - `unistackbot_builtin_plugins` 同步升格为 **100% 零 ROS 纯 CMake 包**，`qualify_algorithm_plugin` 同步升级为 **100% 零 ROS 可执行程序**。
2. **内部算法官方标准基类 `AlgorithmBase`**（与硬件层 `MasterBase` 命名对称）：
   - 在 `unistackbot_contract` 新增纯头文件基类 `unistackbot_contract/algorithm_base.hpp`（继承自底层 `ControlAlgorithm`，**零 ABI v5 破坏、热路径零堆分配**）；
   - 自动托管全部底层样板（`abi_version` 与 Span 校验、关节 `pos/vel/eff` 与传感器观测索引绑定、启动实测锚定、急停/失鲜自动保持、`StepOutput` 信封填充、以及 `kJointServo` / `kDirectReference` / `kBodyTwist` 命令目标路由），算法作者仅需覆写 `onInit` + `onStep`（约 25 行）并加 1 行导出宏即可上线。
3. **外部跨进程极薄 Python 客户端 `RobotClient`（先放入 `unistackbot_demo`，不新开包、不新开仓）**：
   - 在 `unistackbot_demo` 中导出可导入的 Python 模块 `unistackbot_demo`（`from unistackbot_demo import RobotClient`），封装 `rclpy` 节点/自旋、UUID/序号/TTL、`observation_names` 映射、多通道 `InterfaceReference`、急停与两步恢复，让外部 VLA/RL/脚本 5 行代码跑通闭环；
   - 三个现役 demo（`demo_host_client.py`、`demo_joint_stream.py`、`demo_external_algorithm.py`）直接复用 `RobotClient`，保持 CLI 参数 100% 向后兼容。

---

## 二、红线与硬约束

1. **ABI v5 零二进制改动**：`unistackbot_algorithm/control/{algorithm.hpp, capabilities.hpp, contract_version.hpp, types.hpp}` 原有结构体、虚函数签名与 `kAlgorithmAbiVersion = 5` **100% 保持原样**；`plugin_export.hpp` 与 `algorithm_base.hpp` 为纯增量头文件。
2. **热路径零堆分配守恒**：基于 `AlgorithmBase` 实现的插件在 `step()` 热路径中 `heap_calls` 必须为 **0**，并需实测通过 `qualify_algorithm_plugin --check-rt-safe`（5,000 拍零堆分配 + 2× 安全余量）。
3. **其他 4 个仓库零改动**：本轮仅修改 `unistackbot_common` 与 `UniStackBot` 两个仓库；`unistackbot_interfaces`、`unistackbot_hardware`、`unistackbot_robots`、`unistackbot_algorithms` 保持 **0 diff**。
4. **注意 `controller_interface` 边界**：`UnifiedController` 与 `ee_state_broadcaster` 注册给 `ros2_control` `controller_manager` 仍按 `ros2_control` 标准保留 `controller_interface` 的 `pluginlib`；本轮移除的是**算法插件层**（`ControlAlgorithm` 加载器、`unistackbot_builtin_plugins`、`qualify_algorithm_plugin`、`templates/external_algorithm_plugin`）对 `pluginlib` 与 `plugin.xml` 的全部依赖。
5. **既有红线守恒**：全 6 仓 CMake 跨包 `../` = 0；硬件 6 包 + `RobotSystem` 编译 **0 字节告警**；`UniStackBot/README.md` 受保护三章节完整保留；全 6 仓 Markdown 断链 = **0**；`package.xml` 零 `TODO`。

---

## 三、详细执行任务

### 任务 1：`unistackbot_common` 仓新增 `plugin_export.hpp` 与 `AlgorithmBase`

在 `/home/work/project/git_project/UniStackBot/src/unistackbot_common/unistackbot_contract/` 新增两份纯 C++17 零 ROS 头文件及完整零 ROS 单测：

#### 1.1 `include/unistackbot_contract/plugin_export.hpp`
- 定义稳定的纯 C 插件描述符结构体与导出符号约定的最小集合：
  ```cpp
  namespace unistackbot_algorithm {
  struct AlgorithmPluginDescriptor {
    std::uint32_t abi_version;        // = kAlgorithmAbiVersion (5)
    const char * name;                // 唯一插件名，例如 "joint_position_adapter"
    ControlAlgorithm * (*create)();   // 插件 DSO 内构造
    void (*destroy)(ControlAlgorithm *); // 插件 DSO 内析构（防跨 DSO 堆释放）
  };
  }  // namespace unistackbot_algorithm
  ```
- 约定导出 C 符号 `extern "C" const unistackbot_algorithm::AlgorithmPluginDescriptor * unistackbot_list_algorithm_plugins(std::size_t * count)`，支持一个 `.so` 导出 1 个或多个算法插件；
- 提供两个零样板导出宏：
  - 单插件宏：`UNISTACKBOT_EXPORT_ALGORITHM(ClassType, "plugin_name")`
  - 多插件宏：`UNISTACKBOT_EXPORT_ALGORITHMS(...)`（配项宏 `UNISTACKBOT_ALGORITHM_ENTRY(ClassType, "plugin_name")`，让 `unistackbot_builtin_plugins` 单库同时导出 `joint_position_adapter` 与 `external_algorithm_adapter`）；
- 确保宏带 `__attribute__((visibility("default")))`，即使在 `-fvisibility=hidden` 下也能被 `dlsym` 正确解析。

#### 1.2 `include/unistackbot_contract/algorithm_base.hpp`
- 定义 `class AlgorithmBase : public ControlAlgorithm`（位于 `namespace unistackbot_algorithm`，纯头文件、零 ROS）：
  - **初始化视图 `InitContext`**：提供 `dt_s`、`config_path`（`private_config_path`）、`resources`（资源名列表）、`channel_masks`（每资源 `position/velocity/effort` 通道掩码）、`sensor_names`（非关节传感器绑定名列表）；
  - **只读状态视图 `StateView`**（RT 热路径零分配）：
    - `size()`（受控资源数）、`pos(i)`、`vel(i)`、`eff(i)`、`hasPos(i)`/`hasVel(i)`/`hasEff(i)`、`healthy()`、`timestampNs()`、`dtS()`；
    - 传感器访问：`sensorCount()`、`sensorValue(idx)`、`sensorValid(idx)`、`findSensorIndex(name)`（`onInit` 期缓存索引，RT 热路径直接 `O(1)` 下标读取）；
  - **命令目标视图 `TargetView`**（覆盖 `kJointServo`、`kDirectReference`、`kBodyTwist`）：
    - `hasJointTarget()` / `jointTarget(i)` / `speedRate()`；
    - `hasDirectRef(i, channel)` / `directRef(i, channel)`；
    - `hasTwist()` / `twist()`（6 维 `double[6]`）；
    - `stopped()`、`epoch()`；
  - **输出写入器 `CommandWriter`**（零分配直写 `StepOutput`）：
    - `setPosition(i, val, feedforward=false)`、`setVelocity(i, val, feedforward=false)`、`setEffort(i, val, feedforward=false)`；
    - 自动过滤未授权通道，写入后自动更新 `refs.count`；
  - **子类只需覆写的干净钩子**：
    - `virtual bool onInit(const InitContext & ctx, std::string & error)`（默认返回 `true`）
    - `virtual bool onActivate(const StateView & state, std::string & error)`（默认返回 `true`）
    - `virtual Admission onCommand(const AlgorithmCommand & cmd, const StateView & state)`（可选拦截/自定义校验，默认受理受支持命令）
    - `virtual void onStep(const StateView & state, const TargetView & target, CommandWriter & out) = 0;`（唯一必须实现的方法！）
    - `virtual void onDeactivate(bool allow_brake)`（可选）
  - **框架自动托管行为（全部遵循已有安全契约）**：
    - `configure()`：自动校验 `abi_version == 5`、`dt_s` 范围、资源非空与不重名、预分配全部内部缓冲并建立 `pos/vel/eff/sensor` 行索引表（`step()` 中 0 堆分配），默认声明 `rt_safe = true` 与 `kJointServo`/`kDirectReference`/`kBodyTwist`/`kStop`/`kResume` 能力（子类可在 `onInit` 中自定义 `capabilities`）；
    - `activate()`：校验 `anchor_valid` 与观测有效，用实测位置初始化保持缓冲，清零速度和力矩保持值；
    - `submit()`：自动处理 `kStop`（置停止态、递增 `epoch`、锁存当前输出/实测位、速度力矩归零）、`kResume`（清停止闩、不重放旧目标）、自动路由 `kJointServo`（校验非空/有限/已知资源名，拒绝非法输入返回 `kInputInvalid`）、`kDirectReference`（校验资源/通道/有限值）与 `kBodyTwist`（校验 6 维有限值）；
    - `step()`：若观测失鲜/无效或处于停止态，自动输出当前锁存位置 + 速度/力矩归零（`kHolding`），绝不把脏数据交给 `onStep`；正常态调用 `onStep`，自动填充 `StepOutput` 信封（`epoch`、`sequence`、`reference_ttl_ns`、`source_sample_id`、`state`、`output_class`、`command_echo`）。
- **零 ROS 单测（`unistackbot_contract/test/`）**：
  - 编写基于 `AlgorithmBase` + `UNISTACKBOT_EXPORT_ALGORITHM` 的测试插件，验证：编译为 `.so` → `dlopen` 符号解析 → `abi_version` 校验 → `configure`/`activate`/`submit`(`kJointServo`/`kDirectReference`/`kBodyTwist`/`kStop`/`kResume`)/`step`/`deactivate` → **热路径 `operator new`/`malloc` 计数 = 0**；纳入 `ctest` 并在 `unistackbot_common/.github/workflows/ci.yml` 中自动运行。

### 任务 2：`UniStackBot` 仓全面切换纯 `dlopen` 加载并升格 `unistackbot_builtin_plugins` 与 `qualify_algorithm_plugin`

1. **零 ROS 纯 `dlopen` 加载器（`unistackbot_controller/runtime/plugin_loader.hpp/.cpp`）**：
   - 彻底移除 `#include <pluginlib/class_loader.hpp>`；
   - 使用 POSIX `dlopen(path, RTLD_NOW | RTLD_LOCAL)` + `dlsym(..., "unistackbot_list_algorithm_plugins")`：
     - 校验 `descriptor.abi_version == kAlgorithmAbiVersion`（不匹配时给出清晰报错，绝不调用 `create()`）；
     - 包装为 `std::shared_ptr<ControlAlgorithm>(desc.create(), desc.destroy)`（确保跨 DSO 析构安全），`dlopen` 句柄保持进程级驻留（避免静态析构期 `dlclose` 段错误）；
     - 支持两种 `algorithm` 参数写法（100% 兼容现有所有 `controllers.yaml`！）：
       1. **显式 `.so` 路径**：`/abs/path/libmy_algo.so`（若库内仅导出 1 个插件直接加载；多插件库可用 `/abs/path/libfoo.so::plugin_name`）；
       2. **按插件名自动发现**：如 `joint_position_adapter`、`external_algorithm_adapter`、`my_arm_mpc`，自动扫描以下目录中的 `*.so`：
          - 环境变量 `UNISTACKBOT_PLUGIN_PATH`（冒号分隔，最高优先级）；
          - 从 `COLCON_PREFIX_PATH`、`AMENT_PREFIX_PATH`、`CMAKE_PREFIX_PATH`（每个前缀下的 `lib/unistackbot_plugins`）以及 `LD_LIBRARY_PATH`（每个目录及其下 `unistackbot_plugins` 子目录）派生的搜索路径；
          - 当前可执行/库所在路径推算的相邻 `lib/unistackbot_plugins`（便于零 ROS 独立安装目录自动发现）。
   - 将 `plugin_loader.cpp` 直接并入 `unistackbot_algorithm_runtime`（链接 `${CMAKE_DL_LIBS}`），使零 ROS 运行时本身即具备插件加载能力！
2. **`qualify_algorithm_plugin` 升级为 100% 零 ROS 工具**：
   - 移除 `qualify_algorithm_plugin` 对 `pluginlib`、`ament_index_cpp` 的全部依赖；
   - 支持直接传入插件名或 `.so` 路径（如 `qualify_algorithm_plugin --plugin /tmp/libmy_algo.so ...` 与 `--plugin joint_position_adapter ...`）；
   - 验证在**清空 ROS 环境变量**下也能脱离 ROS 独立编译运行（通过 `unistackbot_algorithm_runtime` + `yaml-cpp`）。
3. **精简 `unistackbot_controller/CMakeLists.txt` & `package.xml`**：
   - 删除第 29 行的临时 hack `ament_index_register_resource("packages" PACKAGE_NAME unistackbot_contract)`；
   - `unified_controller` 仅保留 `controller_interface` 自身的 `pluginlib` 导出，不再为算法插件链接或查询 `pluginlib`。
4. **`unistackbot_builtin_plugins` 升格为 100% 零 ROS 纯 CMake 包**：
   - 删除 `control_plugins/joint_position_plugins.xml`；
   - `control_plugins/joint_position_plugins.cpp` 改为 1 行 `UNISTACKBOT_EXPORT_ALGORITHMS(...)` 导出 `joint_position_adapter` 与 `external_algorithm_adapter`（零 `pluginlib` 头文件！）；
   - `unistackbot_builtin_plugins/CMakeLists.txt` 与 `package.xml` 改为 `<build_type>cmake</build_type>`（彻底移除 `ament_cmake` 与 `pluginlib` 依赖），将动态库安装至 `lib/unistackbot_plugins`（并通过 `colcon` dsv/环境变量钩子或标准 `LD_LIBRARY_PATH`/`COLCON_PREFIX_PATH` 搜索自动被 `plugin_loader` 发现）；
   - 保持两份适配器的离线 CTest（含 `--wrap=malloc` 零分配检查）全部通过。
5. **精简 `templates/external_algorithm_plugin/` 为极简纯 CMake + `AlgorithmBase` 样板**：
   - 删除 `adapter/plugin.xml`、`package.xml` 中的 `pluginlib`/`ament_cmake` 依赖，改为**纯 CMake 包** + 继承 **`AlgorithmBase`** + 末尾 1 行 `UNISTACKBOT_EXPORT_ALGORITHM`（代码量大幅精简，直观看清 25 行接入体验！）；
   - 保持 `templates/COLCON_IGNORE`、离线单测、三关准入与仓外 `robot.yaml` 动态加载验证全部通过。

### 任务 3：`UniStackBot/unistackbot_demo` 新增极薄 Python `RobotClient` 并重构 3 个 Demo

1. **在 `unistackbot_demo` 中增加标准可导入 Python 包 `unistackbot_demo/`**：
   - `unistackbot_demo/CMakeLists.txt` 增加 `find_package(ament_cmake_python REQUIRED)` + `ament_python_install_package(${PROJECT_NAME})`；
   - `unistackbot_demo/package.xml` 补齐 `<buildtool_depend>ament_cmake_python</buildtool_depend>`；
   - 新增 `unistackbot_demo/unistackbot_demo/__init__.py` 与 `unistackbot_demo/unistackbot_demo/robot_client.py`，导出 `RobotClient` 与 `RobotState`：
     - **零 ROS 样板使用方式**：
       ```python
       from unistackbot_demo import RobotClient

       with RobotClient("piper_controller") as robot:
           state = robot.wait_ready(timeout_s=10.0)
           robot.send_positions({"joint1": 0.15, ...})
           # 或多通道: robot.send_refs(pos={...}, vel={...}, eff={...})
           # 安全控制: robot.estop(True) / robot.estop(False) / robot.recover()
       ```
     - 支持两种生命周期模式：
       1. **独立极简模式**（默认：`RobotClient("piper_controller")`）：自动按需初始化 `rclpy`、创建内部节点并在后台守护线程自旋，支持 `with` 上下文或显式 `close()` 安全释放；
       2. **共享节点模式**（`RobotClient("piper_controller", node=existing_node)`）：复用调用方已有 `rclpy` 节点，不额外起线程，方便与现有 ROS 节点集成；
     - 提供完整方法：`wait_ready()`、`get_state()`、`send_positions()`、`submit_positions()`、`send_velocities()`、`send_efforts()`、`send_refs()`、`stop()`、`estop(enable=True)`、`recover()`、`dump_flight_recorder(reason="manual")`；
     - `RobotState` 直接暴露友好字典/字段：`positions`、`velocities`、`efforts`、`sensors`（按 `observation_names` 自动拆解，无需手查索引）、`anchored`、`estopped`、`protection_latched`、`protection_reason`、`stop_phase_state`、`mode_epoch`、`raw`（原始 `ControlState` 消息）。
2. **重构 3 个现役 Demo 脚本复用 `RobotClient`（CLI 100% 向后兼容）**：
   - `scripts/demo_host_client.py`、`scripts/demo_joint_stream.py`、`scripts/demo_external_algorithm.py` 全部改为复用 `RobotClient`（保留既有命令行参数、位置参数、输出与退出码，确保 10/10 E2E 与既有文档命令零破坏）；
   - 新增离线单元测试 `unistackbot_demo/test/test_robot_client.py`（mock/stub 验证消息构造、UUID/序号递增、TTL 校验、多通道 `InterfaceReference` 组装与观测字典解析）并在 CI/本地验证通过。

### 任务 4：同步两仓文档与 CI

- 更新 `unistackbot_common/README.md`（补齐 `AlgorithmBase` 与 `UNISTACKBOT_EXPORT_ALGORITHM` 最小示例）与 `.github/workflows/ci.yml`（纳入 `AlgorithmBase` + `dlopen` 零 ROS 测试）；
- 更新 `UniStackBot` 相关指南与文档：
  - `docs/guides/writing_control_algorithm_plugin.md`（主推 `AlgorithmBase` + 1 行 `UNISTACKBOT_EXPORT_ALGORITHM` + 零 `plugin.xml` 的极简路径，同时说明高级用户可直接继承原生 `ControlAlgorithm`）；
  - `docs/guides/getting_started.md`、`docs/guides/multirepo_workspace_guide.md`、`unistackbot_demo/README.md`（展示 5 行 Python `RobotClient` 接入示例）、`unistackbot_controller/README.md`、`CLAUDE.md`、`UniStackBot/README.md`（受保护三章节原文不动）；
  - 纳入本任务单 `docs/architecture/plans/codex_p22_algorithm_base_dlopen_and_robot_client_task.md`，并在 `docs/architecture/plans/README.md` 保持 P21 `已通过审核`、将 P22 标为 `（待独立审核）`。

---

## 四、验收标准（全部实测并保留证据）

### 4.1 静态检查与红线核验
1. 仅 `unistackbot_common` 与 `UniStackBot` 两仓有改动，其余 4 仓（`interfaces`/`hardware`/`robots`/`algorithms`）`git status --short` 干净且 HEAD 未变；
2. `unistackbot_builtin_plugins/` 与 `templates/external_algorithm_plugin/` 扫描 `pluginlib` / `plugin.xml` / `ament_cmake`：**0 命中**；
3. `unistackbot_controller/runtime/` 与 `unistackbot_controller/tools/qualify_algorithm_plugin.cpp` 扫描 `pluginlib` / `ament_index`：**0 命中**；
4. ABI v5 原有 4 份契约头相对 `30d471b` **0 diff**；
5. 全 6 仓 `CMakeLists.txt` 跨包 `../` = **0**；`package.xml` `TODO`/`todo@` = **0**；全 6 仓 Markdown 相对路径链接 **BROKEN = 0、越界 = 0**；`UniStackBot/README.md` 受保护三章节 5,551 字节一致。

### 4.2 零 ROS 独立验证
- 清空 ROS 环境变量（`env -i PATH=/usr/bin:/bin HOME=$HOME`）：
  1. 纯 CMake 编译安装 `unistackbot_common` + `unistackbot_contract` + `unistackbot_builtin_plugins` 至 `/tmp/unistackbot_p22_noros/install`；
  2. 跑通 `unistackbot_contract` 全部 CTest（含新增 `AlgorithmBase` + `dlopen` 零堆分配单测）与 `unistackbot_builtin_plugins` 全部离线单测（含 `--wrap=malloc` 零分配）；
  3. 脱离 ROS 编译并运行模板插件 `templates/external_algorithm_plugin/`（基于 `AlgorithmBase` + 1 行宏）的零 ROS 单测。

### 4.3 双档工作区构建、三关准入、Python `RobotClient` 实测与 10/10 E2E
- **档位 A（核心 5 仓，20 包，`--packages-ignore unistackbot_algorithm unistackbot_algorithm_solvers`）**：
  - 构建至 `/tmp/unistackbot_p22_core5`，退出码 0；硬件 6 包 + `RobotSystem` 共 7 份 `stderr.log` 全为 **0 B**；
  - `robot_config` **11/11 OK**；`unistackbot_demo` `test_robot_client.py` 全部通过；核心 CTest 全通；
  - 用零 ROS `qualify_algorithm_plugin --check-rt-safe` 验证 3 款纯 `dlopen` 插件（`joint_position_adapter`、`external_algorithm_adapter`、以及复制到 `/tmp` 独立编译的 `AlgorithmBase` 模板 `.so`），全部 **3/3 关 PASS 且 `heap_calls = 0`**；
  - 实测 5 行 Python `RobotClient` 闭环脚本连接 `piper_controller`（`joint_servo` 跟踪 + 急停 + 两步恢复）与 `piper_external_controller`（`send_refs` 跟踪），以及 `RobotClient` 驱动 `g1` `whole_body_controller` 29 轴闭环；
  - 实测仓外 `AlgorithmBase` 模板 `.so` 通过 `robot.launch.py config:=... backend:=mock` 动态加载并完成跟踪 + 急停 + 两步恢复；
  - CycloneDDS 下运行 `bash /home/work/project/git_project/UniStackBot/src/UniStackBot/test/run_all.sh`：**10 PASS / 0 FAIL**！
- **档位 B（完整 6 仓，22 包）**：
  - 构建至 `/tmp/unistackbot_p22_all6`，退出码 0（含 `ee_state_broadcaster`）；硬件 6 包 + `RobotSystem` 共 7 份 `stderr.log` 全为 **0 B**。

---

## 五、提交要求

1. 分别在 `unistackbot_common` 与 `UniStackBot` 的 **`unistackbot_22.04`** 分支落盘干净本地提交：
   - `unistackbot_common`：`feat(contract): 新增纯 C 插件导出宏与零分配 AlgorithmBase 基类`
   - `UniStackBot`（建议 2 笔）：
     - `refactor(controller): 切换纯 dlopen 插件加载并升格内置插件与准入工具为零 ROS`
     - `feat(demo): 新增极薄 Python RobotClient 并精简外部插件模板与文档`
2. 确认全部 6 仓 `git status --short` 为空、`git fsck --full` 通过、**严禁执行 `git push`**；
3. 保留 `/tmp/unistackbot_p22_*` 日志供独立审核，并在执行报告中给出最新 Commit SHA 与手动推送命令。
