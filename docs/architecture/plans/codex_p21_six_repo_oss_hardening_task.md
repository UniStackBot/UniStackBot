# Codex P21 任务单：六仓开源化加固（P0 + P1 + `unistackbot_interfaces` 单层扁平化）

> 目标工作区：`/home/work/project/git_project/UniStackBot/src/`（全部 6 个独立 Git 仓库，分支统一为 `unistackbot_22.04`）
> 协作纪律：全部改动仅在 6 个独立仓库的本地 `unistackbot_22.04` 分支提交，**严禁在任何仓库执行 `git push`**；**不得破坏原单仓 `/home/work/project/git_project/UniStackBot_ws/src/UniStackBot`**；注意 5 个卫星仓根目录目前已有更新后的 `README.md` 挂在工作区，请基于当前工作区内容继续完善并随本轮提交收口。

---

## 一、背景与本轮目标

P20 完成了 6 个仓库的物理拆分并通过 10/10 联调，但在外部开源视角审核后发现 5 处高价值 P0/P1 短板及 1 处目录嵌套问题，本轮一次性全部收口：
1. **消除双层嵌套**：`unistackbot_interfaces` 是单包仓库，将 `unistackbot_interfaces/unistackbot_interface/` 扁平化至仓库根目录（保持 ROS 包名 `unistackbot_interface` 不变，下游零破坏）；
2. **P0-1 公开拉取零门槛**：`UniStackBot/workspace.repos` 全部改用匿名可读的 `https://github.com/UniStackBot/<repo>.git`，另提供 `workspace.ssh.repos` 供维护者 SSH 推送使用；
3. **P0-2 清零全部 22 个 `package.xml` 的 `TODO` 元信息**：统一 `<license>Apache-2.0</license>`、规范 `<maintainer>`（清零 `todo@todo.todo`）与版本号；
4. **P0-3 模型仓冗余清理**：核查 `unistackbot_robots/unistackbot_description/arms/piper/original/` 无任何引用后移除以瘦身（保留 `piper` / `stationlite` / `r1_pro` / `g1` 四款机型本体不动，不擅自删除任何机型）；
5. **P1-1 `unistackbot_hardware` 真正实现 100% 零 ROS 纯 CMake 独立构建**：将 6 个硬件包从 `ament_cmake` 升格为纯 `<build_type>cmake</build_type>`（导出标准 `<pkg>::<pkg>` 目标与 `<pkg>Config.cmake`），新增 `scripts/build_standalone.sh`，实现**无 ROS 环境一条命令编译安装 6 包**、**有 ROS 环境无缝 `colcon build`**，且保持 0 字节告警；
6. **P1-2 为全部 6 个仓库补齐轻量 GitHub Actions CI**（`.github/workflows/ci.yml`），覆盖纯零 ROS 编译/单测（`common`、`hardware`）与 ROS 2 Humble 容器构建/单测/断链检查（`interfaces`、`robots`、`algorithms`、`UniStackBot`）。

---

## 二、红线与硬约束

1. **零 ABI / 接口破坏**：严禁改动 `unistackbot_contract`（ABI v5 头文件）、`unistackbot_interface` 的 `.msg`/`.srv`/`.action` 字段定义、硬件 6 包与 `RobotSystem` 的 C++ 业务逻辑、以及 `UnifiedController` / `AlgorithmRuntime` 核心代码。
2. **严禁跨包 `../`**：全部 6 仓中所有 `CMakeLists.txt` 均保持 **0 处 `../`**（特别注意 `unistackbot_hardware` 不可通过写 `add_subdirectory(../...)` 违背红线，独立一键构建走 `scripts/build_standalone.sh`）。
3. **硬件层 0 字节编译告警**：在清空 ROS 的纯 CMake 构建和 ROS 2 双档 `colcon` 构建中，`bus`、`protocol`、`statemachine`、`udp_board_master`、`serial_master`、`canfd_master` 与 `unistackbot_robot_system` 均保持 **0 编译告警**（`-Wall -Wextra -Wpedantic`）。
4. **`UniStackBot/README.md` 受保护章节**：原环境安装、ARM64、CycloneDDS 三章节内容保持完整不删减（允许仅在非受保护区域补充 `workspace.repos` HTTPS 与 `workspace.ssh.repos` 说明）。
5. **全 6 仓零断链**：完成全部改动后，6 个仓库各自内部 Markdown 相对路径链接扫描必须为 **BROKEN = 0、越界跨仓链接 = 0**。

---

## 三、详细执行任务

### 任务 1：`unistackbot_interfaces` 单层扁平化（修改 `unistackbot_interfaces` 仓）

1. 将 `/home/work/project/git_project/UniStackBot/src/unistackbot_interfaces/unistackbot_interface/` 内全部内容（`CMakeLists.txt`、`package.xml`、`msg/`、`srv/`、`action/`、`include/`、`test_contract.cpp` 等）直接上移至仓库根目录 `/home/work/project/git_project/UniStackBot/src/unistackbot_interfaces/`，删除空的 `unistackbot_interface/` 子目录；
2. 保持 `package.xml` 中 `<name>unistackbot_interface</name>` 与 `CMakeLists.txt` 中 `project(unistackbot_interface)` 不变（下游所有 `find_package(unistackbot_interface)`、`from unistackbot_interface.msg import ...`、`colcon build --packages-up-to unistackbot_interface` 均零改动兼容）；
3. 若原内部有 `unistackbot_interface/README.md`，将其有价值内容合并进仓库根目录 `README.md`（删除重复 README），更新 `README.md` 中所有相对链接（如 `msg/Command.msg`、`srv/EmergencyStop.srv`、`include/unistackbot_interface/error_codes.hpp`）与目录树，确保 0 断链。

### 任务 2：P0 清零 `package.xml` `TODO`、切换匿名 HTTPS `workspace.repos` 与模型仓瘦身

1. **全部 6 仓 22 个 `package.xml` 元信息规范化**：
   - 将全部 22 个包（`unistackbot_common` 2、`unistackbot_interfaces` 1、`unistackbot_hardware` 6、`unistackbot_robots` 2、`UniStackBot` 9、`unistackbot_algorithms` 2）的：
     - `<maintainer>` 统一为 `<maintainer email="maintainers@unistackbot.org">UniStackBot Maintainers</maintainer>`（清零所有 `todo@todo.todo`）；
     - `<license>` 统一为 `<license>Apache-2.0</license>`（清零所有 `TODO: Declaration of license` / `TODO: License declaration`）；
     - `<version>` 统一规整为合法语义版本（如 `0.1.0`，保持一致）；
   - 同时顺手核对 `UniStackBot/templates/external_algorithm_plugin/package.xml` 也无 `todo@todo.todo` 或 `TODO`。
2. **`workspace.repos` 公开匿名化**（`UniStackBot` 仓）：
   - 将 `UniStackBot/workspace.repos` 中全部 6 个仓库 URL 改为公开 HTTPS 地址 `https://github.com/UniStackBot/<repo>.git`（`version: unistackbot_22.04`）；
   - 新增 `UniStackBot/workspace.ssh.repos` 保留 `git@github.com:UniStackBot/<repo>.git` 供内部维护者使用；
   - 同步更新 `UniStackBot/README.md`（非受保护区域）与 `UniStackBot/docs/guides/multirepo_workspace_guide.md` 说明两种 `.repos` 用法。
3. **`unistackbot_robots` 冗余原始备份清理**：
   - 核实 `unistackbot_robots/unistackbot_description/arms/piper/original/` 未被任何 xacro、URDF、配置、测试或文档相对链接引用后删除该冗余目录；若 `unistackbot_robots/README.md` 或子目录 README 提及它，同步清理避免断链。

### 任务 3：P1-1 `unistackbot_hardware` 6 包全面升级为 100% 零 ROS 纯 CMake

将 `/home/work/project/git_project/UniStackBot/src/unistackbot_hardware/` 下全部 6 个包（`protocol`、`statemachine`、`bus`、`serial_master`、`canfd_master`、`udp_board_master`）从 `ament_cmake` 改造为与 `unistackbot_common` / `unistackbot_contract` 同款的**纯 CMake 包**：

1. **6 个 `package.xml`**：
   - 将 `<buildtool_depend>ament_cmake</buildtool_depend>` 改为 `<buildtool_depend>cmake</buildtool_depend>`；
   - `<export><build_type>cmake</build_type></export>`；
   - 移除无用的 `ament_lint_auto` / `ament_lint_common` 依赖；保持包间 `<depend>` 依赖关系完整准确，确保 `colcon` 自动按拓扑序编译（`protocol` → `statemachine` → `bus` → `serial`/`canfd`/`udp_board`）。
2. **6 个 `CMakeLists.txt` + `cmake/<pkg>Config.cmake.in`**：
   - 彻底移除 `find_package(ament_cmake REQUIRED)` 与 `ament_*()` 调用；
   - 使用标准 `CMakePackageConfigHelpers` + `install(EXPORT ${PROJECT_NAME}Targets NAMESPACE ${PROJECT_NAME}:: DESTINATION lib/cmake/${PROJECT_NAME})` 安装 `${PROJECT_NAME}Config.cmake`（内含 `find_dependency(...)` 声明上游传递依赖 + `include(${CMAKE_CURRENT_LIST_DIR}/${PROJECT_NAME}Targets.cmake)`，并设置 `${PROJECT_NAME}_INCLUDE_DIRS` 与 `${PROJECT_NAME}_LIBRARIES` 兼容变量）；
   - 保持 `POSITION_INDEPENDENT_CODE ON`、`cxx_std_17`、`-Wall -Wextra -Wpedantic`（零告警）与 `udp_board_master` 的 `fake_board_daemon` 安装路径 `lib/${PROJECT_NAME}` 不变；
   - 核查 `UniStackBot/unistackbot_robot_system/CMakeLists.txt`：确认 `find_package(unistackbot_bus/protocol/statemachine/serial/canfd/udp_board)` 与链接（如 `target_link_libraries` / `ament_target_dependencies`）在纯 CMake 导出下 100% 无缝编译通过且 **0 告警**（如 `robot_system/CMakeLists.txt` 需微调 `target_link_libraries` 消费纯 CMake target，允许做最小 CMake 适配，严禁改动 `.cpp/.hpp` 逻辑）。
3. **新增零 ROS 一键独立构建脚本 `unistackbot_hardware/scripts/build_standalone.sh`**（具可执行权限）：
   - 支持指定 `--common-prefix <dir>`（已安装的 `unistackbot_common` 前缀）与 `--prefix <dir>`（输出安装前缀），在**清空 ROS 环境**下按拓扑顺序 `protocol → statemachine → bus → serial_master → canfd_master → udp_board_master` 纯 CMake 编译安装全部 6 包；
   - 同步更新 `unistackbot_hardware/README.md`，把**纯 CMake 零 ROS 独立编译用法**放在显眼位置，与 `colcon build` 并列展示。

### 任务 4：P1-2 为全部 6 个仓库新增轻量 GitHub Actions CI（`.github/workflows/ci.yml`）

在全部 6 个仓库根目录创建语法合法（通过 Python `yaml.safe_load` 校验）、触发条件为 `push`（`unistackbot_22.04`）与 `pull_request` 的轻量 `.github/workflows/ci.yml`：
1. **`unistackbot_common/.github/workflows/ci.yml`**：`ubuntu-22.04`（无 ROS），安装 `cmake g++ libeigen3-dev`，纯 CMake 编译安装 `unistackbot_common` + `unistackbot_contract`，跑 `unistackbot_contract` CTest、核心快速单测（排除超长压测以控制 CI < 2 分钟）与仓内 Markdown 断链检查；
2. **`unistackbot_hardware/.github/workflows/ci.yml`**：`ubuntu-22.04`（无 ROS），检出 `unistackbot_common` 并纯 CMake 安装，调用 `scripts/build_standalone.sh` 零告警编译 6 包（验证 `-Werror` 或 0 stderr），跑核心离线单测（Protocol/StateMachine/MasterBase/Serial/UDP）与 Markdown 断链检查；
3. **`unistackbot_interfaces/.github/workflows/ci.yml`**：`ros:humble-ros-base` 容器，检出 `unistackbot_common` + 本仓，`colcon build --packages-up-to unistackbot_interface`，跑 `interface_contract` CTest 与 Markdown 断链检查；
4. **`unistackbot_robots/.github/workflows/ci.yml`**：`ros:humble-ros-base` 容器，安装 `ros-humble-xacro`，构建 `unistackbot_description`，对 `piper`、`stationlite`、`r1_pro`、`g1` 执行三后端 `xacro` 展开检查与 Markdown 断链检查；
5. **`unistackbot_algorithms/.github/workflows/ci.yml`**：`ros:humble-ros-base` 容器，安装 `libnlopt-cxx-dev libeigen3-dev liborocos-kdl-dev ros-humble-kdl-parser ros-humble-urdf`，检出 `unistackbot_common` + 本仓，`colcon build --packages-up-to unistackbot_algorithm_solvers`，跑 StationLite / Piper 离线 IK 测试与 Markdown 断链检查；
6. **`UniStackBot/.github/workflows/ci.yml`**：`ros:humble-ros-base` 容器，使用 `vcstool` 按 `workspace.repos` 拉取核心 5 仓（`--packages-ignore unistackbot_algorithm unistackbot_algorithm_solvers`）执行 `colcon build`，校验硬件 6 包 + `RobotSystem` 0 告警，跑 `robot_config` 11/11、核心 CTest 与 Markdown 断链检查。

---

## 四、验收标准（全部实测并保留证据）

### 4.1 静态与结构验收
1. `unistackbot_interfaces/` 扁平化完成：根目录下直接存在 `package.xml`、`CMakeLists.txt`、`msg/`、`srv/`、`action/`、`include/`，且不存在嵌套子目录 `unistackbot_interface/`；
2. 全 6 仓 22 个 `package.xml`（及 `templates/external_algorithm_plugin/package.xml`）扫描 `TODO` / `todo@todo.todo`：**0 命中**；
3. `unistackbot_hardware/` 全部 6 个 `CMakeLists.txt` 与 `package.xml` 扫描 `ament_cmake`：**0 命中**；
4. 全 6 仓 `CMakeLists.txt` 跨包 `../`：**0 命中**；
5. `UniStackBot/workspace.repos` 全部 6 条为 `https://github.com/UniStackBot/*.git`，且通过 `yaml.safe_load` 校验；`workspace.ssh.repos` 合法；
6. 全部 6 份 `.github/workflows/ci.yml` 均通过 Python `yaml.safe_load` 语法校验；
7. 全部 6 仓 Markdown 相对路径链接扫描：**BROKEN = 0、越界跨仓链接 = 0**；`UniStackBot/README.md` 受保护三章节原文完整保留。

### 4.2 零 ROS 纯 CMake 独立构建铁证（`common` + `hardware`）
- 在**清空 ROS 环境变量**（`env -i PATH=/usr/bin:/bin HOME=$HOME`）下：
  1. 纯 CMake 编译安装 `unistackbot_common` + `unistackbot_contract` 至 `/tmp/unistackbot_p21_noros/install`；
  2. 执行 `bash /home/work/project/git_project/UniStackBot/src/unistackbot_hardware/scripts/build_standalone.sh --common-prefix /tmp/unistackbot_p21_noros/install --prefix /tmp/unistackbot_p21_noros/install`，确认全部 6 个硬件包编译退出码 0 且编译 **0 警告**；
  3. 基于该零 ROS 安装前缀跑通硬件离线核心单测（Protocol / StateMachine / MasterBase / Serial / UDP V2 含 TSan）。

### 4.3 ROS 2 工作区双档构建与 10/10 全量 E2E 回归
- **档位 A（核心 5 仓，20 包，`--packages-ignore unistackbot_algorithm unistackbot_algorithm_solvers`）**：
  - 构建至 `/tmp/unistackbot_p21_core5`，退出码 0，硬件 6 包 + `RobotSystem` 共 7 份 `stderr.log` 全为 **0 字节**；
  - `robot_config` 单测 **11/11 OK**；核心 CTest 全通；
  - CycloneDDS 下运行 `bash /home/work/project/git_project/UniStackBot/src/UniStackBot/test/run_all.sh`：**10 PASS / 0 FAIL**！
- **档位 B（完整 6 仓，22 包）**：
  - 构建至 `/tmp/unistackbot_p21_all6`，退出码 0（含 `ee_state_broadcaster` 自动编译），硬件 6 包 + `RobotSystem` 共 7 份 `stderr.log` 全为 **0 字节**；
  - `interface_contract` CTest 通过（验证扁平化后的 `unistackbot_interfaces` 100% 正常）。

---

## 五、提交要求

1. 在 `/home/work/project/git_project/UniStackBot/src/` 下全部 6 个仓库的 **`unistackbot_22.04`** 分支各自完成干净本地提交（一并纳入工作区中已更新的 5 份顶层 `README.md` 及本轮改动；`UniStackBot` 仓纳入本任务单并将 `docs/architecture/plans/README.md` 中 P20 保持已通过审核、P21 标为待独立审核）；
2. 确认全部 6 仓 `git status --short` 为空、`git fsck --full` 通过、**严禁执行 `git push`**；
3. 保留 `/tmp/unistackbot_p21_*` 验收日志供独立审核，并在执行报告中给出 6 仓最新 Commit SHA 与审核通过后的一键手动推送命令。
