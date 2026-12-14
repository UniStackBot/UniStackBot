# Codex P19 任务单：多仓前包边界解耦、外部算法仓模板与六前缀物理隔离验收

> 目标分支：`unistackbot_22.04`（基于 P18 已通过审核的 `99f54d9`）
> 协作纪律：仅本地分批提交，**严禁执行 `git push`**，严禁修改 `dev` / `main` 分支；本轮仍保持单仓演进，先把**未来 6 个独立仓库之间的最后几条包级耦合彻底剪断并用 6 个物理隔离安装前缀实测打通**，为 P20 本地正式物理拆仓清零风险。

---

## 一、背景与已定型的 6 仓终态蓝图

用户已确认未来多仓协作（手臂组 / 底盘组 / 末端组 / 人形组 / 驱控组 / 框架组并行开发）的 6 个基础仓库边界（产品仓 `mos_compat` 暂待定不动）：

| 未来独立仓 | 包含包 | 上游依赖（严格 DAG） |
|---|---|---|
| **#1 `unistackbot_common`**（100% 零 ROS） | `unistackbot_common` + **`unistackbot_contract`**（本轮新抽离） | 无 |
| **#2 `unistackbot_interfaces`**（轻 ROS 接口） | `unistackbot_interface` | 仅 `#1`（不再依赖 KDL/URDF！） |
| **#3 `unistackbot_hardware`**（100% 零 ROS） | `bus`、`protocol`、`statemachine`、`udp_board_master`、`serial_master`、`canfd_master` | 仅 `#1` |
| **#4 `unistackbot_robots`**（公共模型资产） | `unistackbot_description`（`piper`/`stationlite`/`r1_pro`/`g1`）+ `unistackbot_moveit_config` | 无 |
| **#5 `UniStackBot`**（控制框架核心仓） | `unistackbot_controller`、**`unistackbot_builtin_plugins`**（本轮新抽离）、`unistackbot_robot_system`、`unistackbot_sim_control/{core,gazebo,mujoco}`、`unistackbot_bringup`、`unistackbot_tool`、`unistackbot_demo`、`test/` | `#1`、`#2`、`#3`（仿真与 E2E 配合 `#4`；**绝不强依赖 `#6`**） |
| **#6 `unistackbot_algorithms`**（通用运动学/求解器参考仓） | `unistackbot_algorithm`（`urdf_fk`/`ik_solver`/`whole_body`/`chassis`）+ `unistackbot_algorithm_solvers`（`trac_ik`/`analytic_*`/`base_kinematics`/`dualarm_dls`） | 仅 `#1` |
| **#7+ 各业务算法仓**（按团队建） | 手臂 / 底盘 / 末端 / 人形 WBC 等（套用本轮落地的标准 3 层模板） | 仅 `#1` |

当前阻断这 6 个仓物理独立编译的耦合点共有 **3 处**（已通过全仓源码扫描精准定位）：
1. 零 ROS ABI v5 头文件（`unistackbot_algorithm/control/`）与纯 POD `RedundancyPreference` 仍混住在带 `orocos_kdl_vendor`/`kdl_parser`/`urdf` 依赖的 `unistackbot_algorithm` 包里，且 `unistackbot_interface` 为了引 `RedundancyPreference` 被迫依赖整个 `unistackbot_algorithm`；
2. 轻量内置适配器（`joint_position_adapter`、`external_algorithm_adapter`）仍混住在带 TRAC-IK / IKFast 的 `unistackbot_algorithm_solvers` 包里；
3. `unistackbot_controller` 的 `pluginlib` 基类索引名仍写 `"unistackbot_algorithm"`，且 `ee_state_broadcaster` 强依赖 `unistackbot_algorithm`（`urdf_fk`），导致 `#5` 无法在未安装 `#6` 时独立编译。

---

## 二、红线与硬约束

1. **ABI v5 零二进制改动**：`ControlAlgorithm` 的 5 个纯虚方法签名、全部 `types.hpp` / `contract_version.hpp` / `capabilities.hpp` 结构体与枚举、`kAlgorithmAbiVersion = 5`、以及 `unistackbot_interface` 所有 `.msg` / `.srv` 字段定义**100% 保持原样**。
2. **零 ROS 纯度守恒**：`unistackbot_common`、`unistackbot_contract`（新包）、`unistackbot_algorithm_runtime`、6 个 `unistackbot_hardware/*` 包均保持 **0 ROS 源码依赖**；其中 `unistackbot_common` 与 `unistackbot_contract` 必须支持在**清空 ROS 环境变量**下纯 `cmake` 编译与安装。
3. **硬件层零告警守恒**：硬件 6 包 + `unistackbot_robot_system` 保持 **0 字节编译告警**；本轮不得修改硬件 6 包与 `RobotSystem` 的业务逻辑。
4. **既有架构红线守恒**：全仓 CMake 跨包 `../` = 0；`robot.launch.py` 机型硬编码 = 0；`README.md` 环境安装 / ARM64 / CycloneDDS 三章节逐字节保留；全仓 Markdown 断链 = 0。
5. **向后兼容包名与构建**：常规单前缀 `colcon build --packages-skip mos_compat`（现为 **22 包**：原 20 + `unistackbot_contract` + `unistackbot_builtin_plugins`）与全量 `colcon build`（**23 包**，含 `mos_compat`）均须全部通过。

---

## 三、详细执行任务

### 任务 1：抽离零 ROS `unistackbot_contract` 并剪断 `unistackbot_interface → KDL`（建议提交 1）

1. **新建零 ROS 纯 CMake 包 `unistackbot_contract/`**（同 `unistackbot_common/` 一样使用 `<build_type>cmake</build_type>`，零 `ament_cmake` / 零 ROS 依赖）：
   - 迁入原 `unistackbot_algorithm/control/{algorithm.hpp, capabilities.hpp, contract_version.hpp, types.hpp}` 与 `unistackbot_algorithm/ik_solver/redundancy.hpp`；
   - 头文件安装布局保持兼容，同时提供干净路径：
     - `include/unistackbot_algorithm/control/{algorithm.hpp, capabilities.hpp, contract_version.hpp, types.hpp}`（保持全仓既有 `#include "unistackbot_algorithm/control/..."` 零改动编译通过！）
     - `include/unistackbot_contract/redundancy.hpp`（纯 POD `RedundancyType` / `RedundancyPreference`，仍在 `namespace unistackbot_algorithm` 中，零 ABI/类型变更）；
   - `CMakeLists.txt` 导出 header-only `INTERFACE` 目标：
     - 主包：`unistackbot_contractConfig.cmake`，导出目标 `unistackbot_contract::unistackbot_contract`（带版本号 `5.0.0`）；
     - 兼容包：`unistackbot_algorithm_contractConfig.cmake`，导出别名目标 `unistackbot_algorithm::contract`（指向同一接口头目录，保证既有外部代码 `find_package(unistackbot_algorithm_contract REQUIRED)` 零修改继续生效！）；
   - 自带零 ROS 编译自测（校验 `kAlgorithmAbiVersion == 5` 与 `std::is_trivially_copyable_v<RedundancyPreference>` 等静态断言）。
2. **精简 `unistackbot_algorithm/`**：
   - 删除已迁出的 `unistackbot_algorithm/control/` 与旧 `cmake/unistackbot_algorithm_contractConfig.cmake.in`；
   - `unistackbot_algorithm/ik_solver/redundancy.hpp` 改为单行兼容转发 `#include "unistackbot_contract/redundancy.hpp"`；
   - `unistackbot_algorithm/package.xml` 与 `CMakeLists.txt` 改为依赖 `unistackbot_contract`（导出给下游）。
3. **净化 `unistackbot_interface/`**：
   - `unistackbot_interface/package.xml` 与 `CMakeLists.txt`：**移除对 `unistackbot_algorithm` 的依赖**，改为仅依赖 `unistackbot_contract`（彻底摆脱 KDL/URDF 传递依赖！）；
   - `unistackbot_interface/include/unistackbot_interface/robot_command.hpp` 改为 `#include "unistackbot_contract/redundancy.hpp"`；
   - 更新 `unistackbot_interface/test_contract.cpp` 包含路径并验证单测通过。

### 任务 2：抽离轻量 `unistackbot_builtin_plugins` 并解除 `unistackbot_controller` 对 `#6` 强依赖（建议提交 2）

1. **新建轻量内置适配器包 `unistackbot_builtin_plugins/`**（归属未来 `#5 UniStackBot` 主框架仓）：
   - 将 `unistackbot_algorithm_solvers/control_plugins/` 整体迁入 `unistackbot_builtin_plugins/`（包含 `joint_position_adapter.hpp`、`external_algorithm_adapter.hpp`、`joint_position_plugins.cpp`、`joint_position_plugins.xml` 以及 `test/` 离线单测脚本）；
   - `package.xml` 与 `CMakeLists.txt` **仅依赖** `ament_cmake`、`pluginlib`、`unistackbot_common`、`unistackbot_contract`、`yaml-cpp`（**0 KDL、0 TRAC-IK、0 IKFast、0 `unistackbot_algorithm`**！）；
   - 使用 `pluginlib_export_plugin_description_file(unistackbot_contract ...)` 导出 `joint_position_adapter` 与 `external_algorithm_adapter`（插件类名与短名完全不变，既有所有 `controllers.yaml` / `robot.yaml` 零改动！）。
2. **精简 `unistackbot_algorithm_solvers/`**（归属未来 `#6 unistackbot_algorithms` 仓）：
   - 移除已迁出的 `control_plugins/` 目录及对应 CMake 目标；
   - 保留 `trac_ik_solver`、`analytic_piper`、`analytic_stationlite`、`base_kinematics`、`whole_body`、`ik_plugins`（仍正常编译通过）。
3. **解除 `unistackbot_controller` 与 `unistackbot_bringup` 对 `#6` 的强依赖**：
   - `unistackbot_controller/runtime/plugin_loader.cpp` 与 `unistackbot_controller/tools/qualify_algorithm_plugin.cpp`：
     - 将 `pluginlib::ClassLoader<ControlAlgorithm>` 基包名统一从 `"unistackbot_algorithm"` 改为 `"unistackbot_contract"`；
   - 同步更新 `unistackbot_products/mos_compat/CMakeLists.txt`（以及其他注册 `ControlAlgorithm` 插件的 CMakeLists）：将 `ControlAlgorithm` 插件导出基包名同步为 `unistackbot_contract`（`mos_compat` 构建保持通过）；
   - `unistackbot_controller/package.xml` 与 `CMakeLists.txt`：
     - 移除对 `unistackbot_algorithm` 的强依赖，改为强依赖 `unistackbot_contract` + `unistackbot_common` + `unistackbot_interface`；
     - `ee_state_broadcaster` 与 `BUILD_DEBUG_TOOLS=ON` 下的 `fk_tool` 改为 `find_package(unistackbot_algorithm QUIET)` 条件编译：当 `#6` 存在于前缀/工作区时自动编译安装 `ee_state_broadcaster`（保持全量 23 包及 `mos_compat` 兼容），当 `#5` 脱离 `#6` 独立构建时干净跳过、**不报错且零 KDL 依赖**；
     - 注意 `unistackbot_controller/package.xml` 中避免 `<depend>unistackbot_algorithm</depend>`，确保 `colcon` 在无 `#6` 环境下能直接独立构建 `unistackbot_controller`！
   - `unistackbot_bringup/package.xml`：将对 `unistackbot_algorithm_solvers` 的运行依赖改为 `unistackbot_builtin_plugins`（无对 `#6` 的依赖）。

### 任务 3：新增仓外算法插件标准模板、`workspace.repos.example` 与多仓开发指南（建议提交 3）

1. **新增标准仓外算法插件模板 `templates/external_algorithm_plugin/`**（放于仓库 `templates/` 目录，并在 `templates/COLCON_IGNORE` 中放置 `COLCON_IGNORE` 避免常规工作区误把模板当业务包编译，供外部算法团队直接复制作为新仓起点）：
   - 严格按已定型的 3 层骨架实现一个最小可运行的自定义插件（例如 `hold_bias_algorithm` 或 `damped_joint_algorithm`，支持 `kJointServo` / `kStop` / `kResume` + `rt_safe = true` 零堆分配）：
     - `package.xml`（仅依赖 `unistackbot_common`、`unistackbot_contract`、`pluginlib`、`yaml-cpp`）
     - `CMakeLists.txt`（支持纯 `cmake` 零 ROS 编 `core/` 单测 + `colcon` 编 `pluginlib` `.so`，导出至 `unistackbot_contract`）
     - `core/`（零 ROS 纯 C++ 核）
     - `adapter/`（极薄 ABI v5 适配器 + `plugin.xml`）
     - `config/default_params.yaml`
     - `test/`（自带极简测试夹具 + `test_core.cpp` + `run_qualify.sh` 一键调用 `qualify_algorithm_plugin --check-rt-safe`）
     - `README.md`（说明独立克隆、编译、三关准入与挂载进 `UnifiedController` 的完整命令）
2. **新增 `workspace.repos.example`**（仓库根目录或 `docs/guides/`）：
   - 给出符合 `vcstool` 规范的 6 仓 + 业务算法仓声明示例（使用清晰占位 URL 与版本 Tag 说明），配套写入多仓指南。
3. **新增多仓协作指南 `docs/guides/multirepo_workspace_guide.md` 并同步主文档**：
   - 讲清 6 个基础仓（`unistackbot_common`、`unistackbot_interfaces`、`unistackbot_hardware`、`unistackbot_robots`、`UniStackBot`、`unistackbot_algorithms`）与各业务算法仓的依赖 DAG、标准 3 层算法仓模板、`qualify_algorithm_plugin` 交卷门禁与 `vcstool` 工作区装配；
   - 同步更新 `README.md`（逐字节保留环境安装 / ARM64 / CycloneDDS 三章节，同步 22 纯框架包 + 1 `mos_compat` 计数）、`CLAUDE.md`、`docs/README.md`、`docs/guides/getting_started.md`、`docs/guides/writing_control_algorithm_plugin.md`、`unistackbot_controller/README.md`、`unistackbot_algorithm/README.md`、`unistackbot_algorithm_solvers/README.md`；
   - 纳入本任务单 `docs/architecture/plans/codex_p19_multirepo_package_decoupling_and_staging_task.md`，并在 `docs/architecture/plans/README.md` 保持 P18 `已通过审核`、将 P19 标为 `（待独立审核）`。

---

## 四、验收标准（6 个物理隔离前缀铁证 + 全量回归）

### 4.1 静态与零 ROS 净度检查
1. `unistackbot_contract/` 与 `unistackbot_common/` 中 ROS 头文件/依赖扫描：**0 命中**；
2. `unistackbot_interface/package.xml` 与 `CMakeLists.txt` 中 `unistackbot_algorithm` / `kdl` / `urdf` 扫描：**0 命中**；
3. `unistackbot_builtin_plugins/` 中 `unistackbot_algorithm` / `kdl` / `trac_ik` / `ikfast` 扫描：**0 命中**；
4. `unistackbot_controller/package.xml` 中强依赖 `unistackbot_algorithm`：**0 命中**；
5. 全仓 CMake 跨包 `../` = **0**；`robot.launch.py` 硬编码 = **0**；`README.md` 受保护章节 5,551 字节一致；全仓 Markdown 相对路径链接 **BROKEN = 0**；
6. ABI v5 契约头文件内容与 `99f54d9` 逻辑等价（仅路径迁至 `unistackbot_contract/`，`kAlgorithmAbiVersion == 5`，所有 `.msg`/`.srv` 字段 0 改动）。

### 4.2 核心铁证：6 个物理隔离安装前缀逐层构建与验收（模拟 6 独立仓）
在 `/tmp/unistackbot_p19_staged/` 下建立 **6 个完全隔离的安装前缀**，严格按未来 6 仓依赖 DAG 依次构建：
1. **Prefix 1（`#1 unistackbot_common` 仓，清空 ROS 环境纯 `cmake`！）**：
   - `env -i PATH=/usr/bin:/bin HOME=$HOME` 下分别纯 `cmake` 编译并安装 `unistackbot_common` 与 `unistackbot_contract` 至 `prefix_1`，运行两包零 ROS 自测通过；
   - （并补建一份 ROS colcon 索引兼容或验证 `CMAKE_PREFIX_PATH=prefix_1` 被后续 colcon 包正确 `find_package` 消费）。
2. **Prefix 2（`#2 unistackbot_interfaces` 仓）**：
   - 仅加载 `/opt/ros/humble` + `prefix_1`，独立构建 `unistackbot_interface` 至 `prefix_2`，并运行 `test_contract.cpp` 通过。
3. **Prefix 3（`#3 unistackbot_hardware` 仓）**：
   - 仅加载 `/opt/ros/humble` + `prefix_1`，独立构建 6 个硬件包至 `prefix_3`，**6 份 `stderr.log` 全为 0 字节**，硬件离线单测通过。
4. **Prefix 4（`#4 unistackbot_robots` 仓）**：
   - 仅加载 `/opt/ros/humble`（**零内部前置前缀**！），独立构建 `unistackbot_description` + `unistackbot_moveit_config` 至 `prefix_4`。
5. **Prefix 5（`#5 UniStackBot` 主框架仓 — 刻意不加载 `#6`！）**：
   - 仅加载 `/opt/ros/humble` + `prefix_1` + `prefix_2` + `prefix_3` + `prefix_4`（**完全不构建、不加载 `unistackbot_algorithm` 与 `unistackbot_algorithm_solvers`**！），独立构建 `unistackbot_controller`、`unistackbot_builtin_plugins`、`unistackbot_robot_system`、`unistackbot_sim_control/{core,gazebo,mujoco}`、`unistackbot_bringup`、`unistackbot_tool`、`unistackbot_demo` 至 `prefix_5`；
   - 核实 `unistackbot_robot_system` `stderr.log` = **0 字节**；
   - **在此“无 `#6` 的 5 前缀叠加环境”下，直接运行**：
     - `robot_config` 单测（11/11）；
     - `unified_controller_bindings`、`bus_registry`、`robot_system_multichannel`、`sim_channels`；
     - `joint_position_adapter` 与 `external_algorithm_adapter` 离线测试 + `qualify_algorithm_plugin --check-rt-safe`；
     - **`bash test/run_all.sh` 全量 10/10 E2E 必须全部 PASS！**
6. **Prefix 6（`#6 unistackbot_algorithms` 仓）+ 仓外算法插件模板端到端验证**：
   - 仅加载 `/opt/ros/humble` + `prefix_1`（证明 `#6` 只依赖 `#1`！），独立构建 `unistackbot_algorithm` + `unistackbot_algorithm_solvers` 至 `prefix_6`；
   - 将 `templates/external_algorithm_plugin/` 复制到 `/tmp/p19_ext_plugin_ws/src/`（移除 `COLCON_IGNORE`）：
     1. 清空 ROS 环境纯 `cmake` 编译并跑通模板 `core/` 离线单测；
     2. 加载 `prefix_1` + `prefix_5`，独立 `colcon build` 编译出外部插件 `.so`；
     3. 用 `qualify_algorithm_plugin --check-rt-safe` 对该外部模板插件跑通三关准入（`heap_calls=0`）；
     4. 用仓外临时 `robot.yaml` + `robot.launch.py config:=... backend:=mock` 动态加载该外部模板插件，实测发送目标跟踪到位 + 急停锁存 + 两步恢复！

### 4.3 常规单前缀双档构建回归
- `/tmp/unistackbot_p19_pure`（`--packages-skip mos_compat`，22/22 包，退出码 0，硬件 6 包 + `RobotSystem` 7 份 `stderr.log` 全 0 B）；
- `/tmp/unistackbot_p19_full`（全量含 `mos_compat`，23/23 包，退出码 0，硬件 6 包 + `RobotSystem` 7 份 `stderr.log` 全 0 B，且全量下 `ee_state_broadcaster` 自动编译安装成功）。

---

## 五、提交要求

1. 按 3 笔本地提交落盘（仍在 `unistackbot_22.04` 分支）：
   - Commit 1：`refactor(contract): 抽离零 ROS unistackbot_contract 并解除 unistackbot_interface 对 KDL/URDF 依赖`
   - Commit 2：`refactor(plugins): 抽离轻量 unistackbot_builtin_plugins 并解除主框架对 unistackbot_algorithm 强依赖`
   - Commit 3：`feat(multirepo): 新增外部算法插件标准模板、workspace.repos 示例与多仓协作指南`
2. 保持 `git status --short` 为空，`dev`（`bc0ac3f`）与 `main`（`d225c39`）指针不变，**严禁执行 `git push`**。
3. 保留 `/tmp/unistackbot_p19_staged/`、`/tmp/unistackbot_p19_pure/`、`/tmp/unistackbot_p19_full/` 与验收日志供独立审核。
