# Codex P20 任务单：本地六仓物理拆分与多仓工作区全栈联调

> 源单仓基线：`/home/work/project/git_project/UniStackBot_ws/src/UniStackBot`（`unistackbot_22.04` @ `540123a`，P19 已通过审核）
> 目标多仓工作区：`/home/work/project/git_project/UniStackBot/src/`（6 个已克隆空仓，对应 `git@github.com:UniStackBot/*.git`）
> 分支统一规范：全部 6 个新仓库统一创建并提交在 **`unistackbot_22.04`** 分支。
> 协作纪律：**严禁在任何仓库执行 `git push`**；**不得破坏原单仓**（原单仓保留作对照基线，产品包 `mos_compat` 暂留原单仓，不迁入新开源 6 仓）。

---

## 一、目标工作区与 6 仓精确映射表

目标工作区 `/home/work/project/git_project/UniStackBot/src/` 下已就绪的 6 个空仓及迁入内容如下（总计 **22 个纯通用包**，0 遗漏、0 重复）：

| # | 目标仓库路径 | 远端 `origin` | 迁入包与核心资产 | 顶层配套文件 |
|---|---|---|---|---|
| **1** | `/home/work/project/git_project/UniStackBot/src/unistackbot_common` | `git@github.com:UniStackBot/unistackbot_common.git` | `unistackbot_common/`<br>`unistackbot_contract/` | `README.md`、`LICENSE`、`.gitignore` |
| **2** | `/home/work/project/git_project/UniStackBot/src/unistackbot_interfaces` | `git@github.com:UniStackBot/unistackbot_interfaces.git` | `unistackbot_interface/` | `README.md`、`LICENSE`、`.gitignore` |
| **3** | `/home/work/project/git_project/UniStackBot/src/unistackbot_hardware` | `git@github.com:UniStackBot/unistackbot_hardware.git` | `bus/`、`protocol/`、`statemachine/`、`udp_board_master/`、`serial_master/`、`canfd_master/`<br>（原 `unistackbot_hardware/` 下的 6 个零 ROS 包 + `docs/bus/` 硬件总线设计文档） | `README.md`（基于原 `unistackbot_hardware/README.md` 同步）、`LICENSE`、`.gitignore` |
| **4** | `/home/work/project/git_project/UniStackBot/src/unistackbot_robots` | `git@github.com:UniStackBot/unistackbot_robots.git` | `unistackbot_description/`（含 `piper` / `stationlite` / `r1_pro` / `g1` 及 G1 上游 `BSD-3-Clause` `LICENSE`）<br>`unistackbot_moveit_config/` | `README.md`、`LICENSE`、`.gitignore` |
| **5** | `/home/work/project/git_project/UniStackBot/src/UniStackBot` | `git@github.com:UniStackBot/UniStackBot.git` | `unistackbot_controller/`、`unistackbot_builtin_plugins/`、`unistackbot_robot_system/`、`unistackbot_sim_control/`（`core`/`gazebo`/`mujoco`）、`unistackbot_bringup/`、`unistackbot_tool/`、`unistackbot_demo/`、`templates/`（保留 `templates/COLCON_IGNORE`）、`test/`、`docs/` | `workspace.repos`、`README.md`、`CLAUDE.md`、`LICENSE`、`.gitignore` |
| **6** | `/home/work/project/git_project/UniStackBot/src/unistackbot_algorithms` | `git@github.com:UniStackBot/unistackbot_algorithms.git` | `unistackbot_algorithm/`<br>`unistackbot_algorithm_solvers/` | `README.md`、`LICENSE`、`.gitignore` |

> **边界说明**：
> - `unistackbot_products/mos_compat` 暂按用户要求待定，**不迁入上述 6 个公开仓**（保留在原单仓 `/home/work/project/git_project/UniStackBot_ws/src/UniStackBot` 中）。
> - 复制资产时严禁带入任何 `__pycache__`、`.pyc`、`build/`、`install/`、`log/`、`.claude/` 或原 `.git/` 目录。

---

## 二、红线与硬约束

1. **6 仓源码核心零破坏**：除必要的跨仓相对路径修复（如文档相对链接、`workspace.repos` 真实 URL、`test_robot_config.py` 支持同级 `unistackbot_robots` 查找）外，**严禁改动任何 C++ 业务逻辑、ABI v5 头文件、`.msg`/`.srv` 字段与机器人配置参数**。
2. **分支与远端纪律**：
   - 每个仓库均保留现有 `origin` URL（`git@github.com:UniStackBot/<repo>.git`），严禁改动 `origin`；
   - 每个仓库均使用 `git checkout -b unistackbot_22.04` 在 **`unistackbot_22.04`** 分支落盘干净初始提交；
   - **严禁执行 `git push`**（待独立审核通过后由用户手动统一推送）。
3. **零 ROS 与硬件零告警守恒**：
   - `#1 unistackbot_common` 必须支持清空 ROS 环境下纯 `cmake` 独立构建、安装与自测；
   - `#3 unistackbot_hardware` 6 个包保持 0 ROS 源码依赖，编译 `stderr.log` 全为 **0 字节**；
   - `#5 UniStackBot` 的 `unistackbot_robot_system` 编译 `stderr.log` 为 **0 字节**，且**仅加载 `#1 + #2 + #3 + #4 + #5`（不编译 `#6 unistackbot_algorithms`）即可编译通过并跑通全部 10/10 E2E**！
4. **`README.md` 受保护章节与全仓零断链**：
   - `#5 UniStackBot/README.md` 必须完整保留原仓 Ubuntu 22.04 / ROS 2 Humble 环境安装、ARM64、CycloneDDS 三个章节（逐字节不删减），并在快速上手处改为基于真实 `workspace.repos` 的 6 仓拉取与 `colcon build` 流程；
   - 全部 **6 个新仓库** 各自内部 Markdown 相对路径链接扫描：**BROKEN = 0**（原单仓文档中指向已迁出包的相对路径，如 `unistackbot_common/README.md`、`unistackbot_description/...`、`unistackbot_hardware/...`，在 `#5` 中改为清晰的 GitHub 仓链接 `https://github.com/UniStackBot/<repo>` 或无断链文字描述，绝不留失效本地相对路径！）。
5. **保持原单仓完好**：原单仓 `/home/work/project/git_project/UniStackBot_ws/src/UniStackBot` 仅保持干净状态（无需在原单仓删包），供随时对照；如在原单仓同步纳入 P20 任务单与 `plans/README.md` 更新，可在原单仓记 1 笔纯文档提交，不动原单仓代码。

---

## 三、详细执行任务

### 任务 1：初始化 6 个仓库的 `unistackbot_22.04` 分支并迁移资产

对 `/home/work/project/git_project/UniStackBot/src/` 下 6 个仓库逐一操作：
1. 核对 `git remote -v` 指向 `git@github.com:UniStackBot/<repo>.git` 且为空仓，切换到分支 `unistackbot_22.04`（`git checkout -b unistackbot_22.04`）；
2. 从源单仓 `540123a` 按第一章映射表精确拷贝各包源码与资产（剔除 `__pycache__` 等临时文件），保留文件可执行权限（`*.sh`、`*.py` 可执行位不丢失！）；
3. 为全部 6 个仓库配齐顶层 `LICENSE`（复制源单仓根目录 `LICENSE`；`unistackbot_robots` 同时完整保留 `unistackbot_description/humanoids/g1/LICENSE` 等上游许可）与 `.gitignore`；
4. 为每个独立仓编写精炼、准确的顶层 `README.md`：
   - `unistackbot_common/README.md`：说明两包定位（零 ROS 基础组件 + ABI v5 契约）、纯 CMake 独立安装命令与单测命令；
   - `unistackbot_interfaces/README.md`：说明 ROS 2 接口消息/服务总览（依赖 `unistackbot_common`）与构建命令；
   - `unistackbot_hardware/README.md`：基于原硬件 README，补齐单独调用方式（零 ROS 离线单测 + 并入主工作区 `colcon build`）并链接仓内 `docs/bus/` 设计文档；
   - `unistackbot_robots/README.md`：列出 4 款开源多形态机型（`piper`、`stationlite`、`r1_pro`、`g1`）自由度、上游许可、`display.launch.py` 可视化与三后端说明；
   - `unistackbot_algorithms/README.md`：说明通用运动学与参考求解器包（仅依赖 `unistackbot_common`）、如何按需加入工作区构建及离线单测命令；
   - `UniStackBot/README.md`：保留环境安装 / ARM64 / CycloneDDS 三章节原文，顶部新增 `UniStackBot` 组织 6 仓总览表与 `vcs import src < workspace.repos && colcon build` 一键拉取构建流程，并同步 `UniStackBot/CLAUDE.md` 与 `UniStackBot/docs/` 中所有跨仓链接。

### 任务 2：生成真实 `workspace.repos` 并完成跨仓路径适配

1. 在 `/home/work/project/git_project/UniStackBot/src/UniStackBot/workspace.repos` 写入真实可用的 `vcstool` 配置（同时可保留说明注释给出 HTTPS 地址对照）：
   ```yaml
   repositories:
     unistackbot_common:
       type: git
       url: git@github.com:UniStackBot/unistackbot_common.git
       version: unistackbot_22.04
     unistackbot_interfaces:
       type: git
       url: git@github.com:UniStackBot/unistackbot_interfaces.git
       version: unistackbot_22.04
     unistackbot_hardware:
       type: git
       url: git@github.com:UniStackBot/unistackbot_hardware.git
       version: unistackbot_22.04
     unistackbot_robots:
       type: git
       url: git@github.com:UniStackBot/unistackbot_robots.git
       version: unistackbot_22.04
     UniStackBot:
       type: git
       url: git@github.com:UniStackBot/UniStackBot.git
       version: unistackbot_22.04
     unistackbot_algorithms:
       type: git
       url: git@github.com:UniStackBot/unistackbot_algorithms.git
       version: unistackbot_22.04
   ```
   （删除过时的 `workspace.repos.example` 或同步将其内容与 `workspace.repos` 对齐并补充外部业务算法仓注释段。）
2. **核查并微调多仓路径解析**：
   - `UniStackBot/unistackbot_bringup/test/test_robot_config.py`：在 `share(self, package)` 中补充对多仓布局的源码回退查找（`BRINGUP.parent / package` → `BRINGUP.parents[1] / 'unistackbot_robots' / package` → `get_package_share_directory(package)`），确保无论是否提前 `source install/setup.bash`，纯 Python `unittest` 在多仓工作区下均能 11/11 直接通过！
   - 核查 `UniStackBot/test/e2e/lib/host_test_common.sh` 及全部 10 条 `test/e2e/*.sh`、`test/run_all.sh` 在新路径 `/home/work/project/git_project/UniStackBot/src/UniStackBot` 下能正确解析 `workspace`、`install/setup.bash` 和 `fixtures/real_udp_loopback/`。
   - 核查 `UniStackBot/unistackbot_controller/unified_controller/test/run_slot_runtime_test.sh` 等离线测试脚本在多仓布局下支持通过 `UNISTACKBOT_COMMON_DIR` / 同级 `../unistackbot_common` 或安装前缀找到 `unistackbot_common` 与 `unistackbot_contract` 头文件。

### 任务 3：全量多仓工作区构建、零 ROS 独立验证与 10/10 E2E 联调

在 `/home/work/project/git_project/UniStackBot` 执行完整端到端实测（构建输出放隔离前缀 `/tmp/unistackbot_p20_ws/` 或 `/home/work/project/git_project/UniStackBot/{build,install,log}` 外的隔离前缀 `/tmp/unistackbot_p20_ws/`，避免污染工作区，或如要在工作区根目录生成则确保 6 个仓库各自 `git status --short` 均为干净）：

1. **静态净度检查（覆盖全部 6 个新仓）**：
   - 每个仓内 `CMakeLists.txt` 跨包 `../` = **0**；
   - `#1 unistackbot_common` 与 `#3 unistackbot_hardware` 零 ROS 源码扫描 = **0**；
   - 逐仓运行 Markdown 相对路径链接扫描：**全部 6 个仓库 BROKEN = 0**；
   - `#5 UniStackBot/README.md` 受保护环境/ARM64/CycloneDDS 三章节 5,551 字节逐字节一致；
   - 核验 6 个仓库包总数 = **22 包**（无重复包名、无 `mos_compat`、`templates/COLCON_IGNORE` 生效）。
2. **独立零 ROS 验证**：
   - 清空 ROS 环境变量（`env -i PATH=/usr/bin:/bin HOME=$HOME`），在 `#1 unistackbot_common` 独立纯 `cmake` 构建安装 `unistackbot_common` + `unistackbot_contract` 并跑通全部零 ROS 单测；
   - 在 `#3 unistackbot_hardware` 独立跑通硬件离线核心单测（Protocol / StateMachine / MasterBase / Serial / UDP / vCAN 视环境）。
3. **两档多仓工作区构建验收**（均使用 `/home/work/project/git_project/UniStackBot/src` 作为 `--base-paths`）：
   - **档位 A（核心 5 仓，跳过 `#6 unistackbot_algorithms`，共 20 包）**：
     - `colcon build --base-paths /home/work/project/git_project/UniStackBot/src --paths '/home/work/project/git_project/UniStackBot/src/unistackbot_common/*' ...`（或 `--packages-skip unistackbot_algorithm unistackbot_algorithm_solvers`）至 `/tmp/unistackbot_p20_core5/`，退出码 0；
     - 硬件 6 包 + `unistackbot_robot_system` 共 7 份 `stderr.log` 全为 **0 字节**；
     - 在此 5 仓环境下（使用 CycloneDDS）运行：
       - `python3 -m unittest discover -s /home/work/project/git_project/UniStackBot/src/UniStackBot/unistackbot_bringup/test -v`（**11/11 OK**）；
       - 核心 CTest（`unified_controller_bindings`、`bus_registry`、`robot_system_multichannel`、`sim_channels`）；
       - **`bash /home/work/project/git_project/UniStackBot/src/UniStackBot/test/run_all.sh`：10 PASS / 0 FAIL！**
   - **档位 B（完整 6 仓，全量 22 包）**：
     - `colcon build --base-paths /home/work/project/git_project/UniStackBot/src` 至 `/tmp/unistackbot_p20_all6/`，退出码 0（22/22，且 `ee_state_broadcaster` 自动编译成功）；
     - 硬件 6 包 + `unistackbot_robot_system` 共 7 份 `stderr.log` 全为 **0 字节**；
     - 用 `qualify_algorithm_plugin --check-rt-safe` 复核 `joint_position_adapter` 与 `external_algorithm_adapter`（`heap_calls=0`），并实测一条 `demo_joint_stream.py`（如 `g1` 或 `piper`）。

### 任务 4：6 仓本地整洁提交（严禁 `git push`）

- 为 `/home/work/project/git_project/UniStackBot/src/` 下 6 个仓库各自在 `unistackbot_22.04` 分支创建 1 笔清晰的初始提交（如 `chore(init): 初始化 <repo> 独立仓库（自 UniStackBot 540123a 拆分）`）；
- 核对 6 个仓库全部满足：
  - 当前分支均为 `unistackbot_22.04`；
  - `git status --short` 全部为空；
  - `git remote -v` 全部指向 `git@github.com:UniStackBot/<repo>.git`；
  - 全程未执行任何 `git push`。
- 在原单仓 `/home/work/project/git_project/UniStackBot_ws/src/UniStackBot` 仅将本任务单与 `docs/architecture/plans/README.md`（P19 保持已通过审核、P20 标为待独立审核）提交 1 笔纯文档提交（不动原单仓任何代码），并在 `#5 UniStackBot/docs/architecture/plans/` 保持同步。

---

## 四、交付报告要求

在执行报告中如实给出：
1. 6 个新仓库的精确路径、分支名、初始 Commit SHA、包清单与体积；
2. 静态检查（零 `../`、零 ROS 纯度、6 仓 Markdown 断链数、受保护章节校验）；
3. 零 ROS 独立构建、档位 A（5 仓 20 包 + 10/10 E2E）与档位 B（6 仓 22 包 + 14 份硬件 `stderr.log` = 0 B）实测结果与日志路径；
4. 6 条供用户审核通过后一键手动执行的 `git push -u origin unistackbot_22.04` 命令。
