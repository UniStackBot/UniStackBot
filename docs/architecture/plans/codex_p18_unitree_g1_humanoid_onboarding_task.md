# Codex P18 任务单：开源双足人形 Unitree G1（29 DoF）全栈导入与零改动核心验证

> 目标分支：`unistackbot_22.04`（基于 P17 已通过审核并同步远端的 `e349399`）
> 协作纪律：仅本地分批提交，**严禁执行 `git push`**，严禁修改 `dev` / `main` 分支；严格遵守**“接入全新形态机器人零改动框架核心”**的架构试金石红线。

---

## 一、背景与目标

随着 P17 彻底清除内部原型，当前仓内保留了 3 款公开样机（单臂 `piper`、双臂 `stationlite`、轮式双臂 `r1_pro`），唯独 `unistackbot_description/humanoids/` 仍为空占位（`.gitkeep`）。

本轮引入开源社区最具代表性的双足人形机器人 **Unitree G1（29 DoF，BSD-3-Clause）**，完成从上游开源模型导入到多后端闭环验收的完整实战演练：
1. **补齐第四大机器人形态**：单臂（7 轴）+ 双臂（12 轴）+ 轮式双臂（24 轴）+ **双足人形（29 轴）**，四大形态全通 `mock` + `MuJoCo` + `Gazebo` 展开；
2. **检验架构试金石**：引入全新的 29 轴双足人形（5 域分治 `left_leg` / `right_leg` / `waist` / `left_arm` / `right_arm` ↔ 29 轴全身合一 `whole_body`），**框架 C++ 核心代码、`robot.launch.py`、`robot_config.py` 与 `unistackbot_description/CMakeLists.txt` 保持 0 字节改动**；
3. **验证全部核心能力**：5 控制器并发激活与 29 轴唯一接口认领、双向 `--strict` 原子热切、整机广播急停 + 5 份 MCAP 自动落盘 + `supervisor` 三域监控、悬吊台架版 MuJoCo 29 轴物理闭环与连续弧度流示例 `demo_joint_stream.py`。

---

## 二、红线与硬约束

1. **框架核心零改动**（最终必须通过 `git diff --stat e349399..HEAD -- ...` 验证为空）：
   - `unistackbot_common/`
   - `unistackbot_algorithm/`
   - `unistackbot_algorithm_solvers/`
   - `unistackbot_hardware/`
   - `unistackbot_robot_system/`
   - `unistackbot_sim_control/`（源码；允许仅同步 `mujoco/README.md` / `gazebo/README.md` 文档说明）
   - `unistackbot_controller/`
   - `unistackbot_interface/`
   - `unistackbot_bringup/launch/robot.launch.py`
   - `unistackbot_bringup/unistackbot_bringup/robot_config.py`
   - `unistackbot_bringup/scripts/`
   - `unistackbot_description/CMakeLists.txt`（已原生包含 `install(DIRECTORY arms mobile_manipulators humanoids ...)`，无需任何修改）
   - 若在导入过程中发现任何真正必须修改核心契约才能支持的框架缺陷，**立即停止并如实上报，严禁悄悄绕开红线修改核心**。
2. **开源合规与资产精简**：
   - 仅从官方开源仓库获取 **Unitree G1 29-DoF** 资产（优先 `unitreerobotics/unitree_ros` 的 `robots/g1_description/`，必要时交叉核对 `google-deepmind/mujoco_menagerie` 的 `unitree_g1/`）；
   - 必须原样保留上游 `BSD-3-Clause` 许可文件至 `unistackbot_description/humanoids/g1/LICENSE`，并在 `unistackbot_description/humanoids/g1/README.md` 中完整记录上游仓库 URL、拉取 commit SHA、协议与改造说明；
   - **严格裁剪未引用资产**：只保留 `g1_29dof.urdf` 与 `g1.xml` 实际引用的 mesh（不导入 `g1_23dof`、`dex3` / `inspire` 灵巧手或其他未引用文件，不保留 `original/` 原始冗余包），保持目录精简可控。
3. **既有质量红线**：
   - `README.md` 环境安装 / ARM64 / CycloneDDS 三章节逐字节保留；
   - 硬件 6 包 + `unistackbot_robot_system` 双档构建 14 份 `stderr.log` 全为 **0 字节**；
   - 全仓 CMake 跨包 `../` 为 0；全仓 Markdown 断链为 **0**。

---

## 三、详细执行任务

### 任务 1：导入精简版 Unitree G1 29-DoF 模型与三后端描述（建议提交 1）

在 `unistackbot_description/humanoids/g1/` 下落地精简资产（同时删除空的 `unistackbot_description/humanoids/.gitkeep`）：

```text
unistackbot_description/humanoids/g1/
├── LICENSE                       # 上游 BSD-3-Clause 版权声明原文
├── README.md                     # 上游来源/SHA、29 轴拓扑与限位表、悬吊 vs 浮基座 MuJoCo 说明
├── meshes/                       # 仅保留 g1_29dof 实际引用的 STL/OBJ 网格
├── urdf/
│   ├── g1.urdf.xacro             # 顶层入口（统一参数 use_world / use_ros2_control / use_gazebo / headless）
│   ├── g1_macro.xacro            # 由上游 g1_29dof.urdf 转换，mesh 路径统一为 package://unistackbot_description/humanoids/g1/meshes/...
│   └── g1.ros2_control.xacro     # 29 轴三后端声明（mock: SimControlHardware / mujoco: MujocoSystemInterface / gz: GazeboSimSystem）
└── mujoco/
    ├── g1.xml                    # 默认 MuJoCo 闭环模型：悬吊台架固定骨盆（如 z=0.80 m）+ 29 轴位置伺服执行器 + 真实质量/惯量/限位 + IMU
    └── g1_freebase.xml           # 保留上游自由浮基座（freejoint）+ 地面接触模型，供后续 RL/步态策略直接使用
```

关键工程约束：
- **29 轴关节全集**（与上游 `g1_29dof.urdf` 逐名对齐，**禁止随意改名**）：
  - 左腿（6）：`left_hip_pitch_joint`, `left_hip_roll_joint`, `left_hip_yaw_joint`, `left_knee_joint`, `left_ankle_pitch_joint`, `left_ankle_roll_joint`
  - 右腿（6）：`right_hip_pitch_joint`, `right_hip_roll_joint`, `right_hip_yaw_joint`, `right_knee_joint`, `right_ankle_pitch_joint`, `right_ankle_roll_joint`
  - 腰部（3）：`waist_yaw_joint`, `waist_roll_joint`, `waist_pitch_joint`
  - 左臂（7）：`left_shoulder_pitch_joint`, `left_shoulder_roll_joint`, `left_shoulder_yaw_joint`, `left_elbow_joint`, `left_wrist_roll_joint`, `left_wrist_pitch_joint`, `left_wrist_yaw_joint`
  - 右臂（7）：`right_shoulder_pitch_joint`, `right_shoulder_roll_joint`, `right_shoulder_yaw_joint`, `right_elbow_joint`, `right_wrist_roll_joint`, `right_wrist_pitch_joint`, `right_wrist_yaw_joint`
  - （注：若上游 `g1_29dof.urdf` 中某些关节名细节略有出入，以上游 `g1_29dof.urdf` 为单一事实源，保持 URDF / `ros2_control` / MJCF / `bringup` 配置四处逐字一致。）
- **三后端声明要求**：
  - `g1.ros2_control.xacro` 对 29 个关节全部声明 `<command_interface name="position"/>` 与 `position` / `velocity` / `effort` 三个状态接口，以及与 `g1_macro.xacro` 逐轴对齐的 `min` / `max` / `max_velocity` 参数；
  - `use_gazebo == 'mujoco'` 指向 `$(find unistackbot_description)/humanoids/g1/mujoco/g1.xml`（悬吊台架固定骨盆版，避免未跑平衡步态算法时倒地卡腿，同时保持 29 轴物理惯量、重力与位置伺服闭环）；
  - `use_gazebo == 'ign'` 声明 `gz_ros2_control/GazeboSimSystem` 与 `gz_ros2_control::GazeboSimROS2ControlPlugin`（参数路径指向 `config/robots/g1/controllers.yaml`）。
- **验证静态展开**：`mock` / `mujoco` / `gz` 三种 `xacro` 展开均退出码 0，且各恰含 29 个 `<joint>` 控制声明；`g1.xml` 与 `g1_freebase.xml` 均通过 MuJoCo 原生库加载校验无警告/报错。

### 任务 2：新增 `config/robots/g1/` 5 域分治 ↔ 全身合一分层配置与单测（建议提交 2）

在 `unistackbot_bringup/config/robots/g1/` 下创建标准 `unistackbot.robot/1` 配置集：

```text
unistackbot_bringup/config/robots/g1/
├── robot.yaml
├── controllers.yaml
├── left_leg_algorithm.yaml
├── right_leg_algorithm.yaml
├── waist_algorithm.yaml
├── left_arm_algorithm.yaml
├── right_arm_algorithm.yaml
├── whole_body_algorithm.yaml
└── whole_body_external_algorithm.yaml
```

配置设计要点：
- **全部使用 `type: unistackbot_controller/UnifiedController`** 与经典 ROS `*_controller` 实例名：
  - `mode:=split`（默认）：
    - `active`: `[left_leg_controller, right_leg_controller, waist_controller, left_arm_controller, right_arm_controller]`（5 控制器并发，认领 6+6+3+7+7 = 29 轴）
    - `inactive`: `[whole_body_controller]`
  - `mode:=single`：
    - `active`: `[whole_body_controller]`（1 控制器独占全部 29 轴）
    - `inactive`: `[left_leg_controller, right_leg_controller, waist_controller, left_arm_controller, right_arm_controller]`
  - `algorithm_mode:=internal`（默认）：各控制器均走 `joint_position_adapter`；
  - `algorithm_mode:=external`：通过 `overrides` 将 5 个分域控制器与 `whole_body_controller` 统一覆盖为 `external_algorithm_adapter` + `whole_body_external_algorithm.yaml`（外部 RL / VLA 策略可直接切进来直推 29 轴参考）。
- **安全与观测绑定**：
  - 每个控制器绑定自身控制域全部关节的 `position` + `velocity` 观测；
  - 29 轴逐资源急停策略 `estop_policies` 全部显式声明为 `hold_position`（不断使能锁当前位）；
  - 各算法 YAML 中的逐关节 `min` / `max` 与 `g1_macro.xacro`、`g1.ros2_control.xacro`、`g1.xml` 严格一致。
- **更新 `unistackbot_bringup/test/test_robot_config.py`**：
  - 内置机型集合扩展为 `('piper', 'stationlite', 'r1_pro', 'g1')`；
  - 新增 `test_g1_limits_and_bindings`：验证 `g1` 四种组合（`split`/`single` × `internal`/`external`）加载成功、5 个分域控制器认领 29 个互不重叠接口且并集等于 `whole_body_controller` 的 29 个接口，以及 29 轴限位在 `g1_macro.xacro` / `g1.ros2_control.xacro` / `g1.xml` / `whole_body_algorithm.yaml` / `whole_body_external_algorithm.yaml` 五源逐轴对账一致。

### 任务 3：新增双足人形端到端验收 `verify_g1_humanoid.sh` 并同步文档（建议提交 3）

1. **新增 `test/e2e/verify_g1_humanoid.sh` 与 `test/e2e/lib/g1_humanoid_check.py`**（并纳入 `test/run_all.sh`，使全量回归升为 **10 条**）：
   - **场景 A（`mock` `mode:=split` + `use_supervisor:=true` + `flight_recorder`）**：
     - 核实 5 个活跃控制器 + 1 个待机 `whole_body_controller` 加载就绪，认领 **29 个唯一位置接口**，`/supervisor/alerts` 初始为 `STATE_OK`；
     - 5 个控制域（左腿、右腿、腰部、左臂、右臂）同时下发非零弧度目标并验证全部跟踪到位；
     - 发布 `/robot/emergency_stop = true`：验证 5 个活跃控制器全部进入急停锁存且位置无漂移、新命令被拒（`reason_code=13`）、`supervisor` 上报 5 控制器 `HOST_ESTOP`、5 份自动落盘 `.mcap` 全部通过 `inspect_flight_mcap.py` CRC 校验与触发原因校验；
     - 逐控制器完成两步恢复（`emergency_stop(false)` → `recover`），`supervisor` 回到 `STATE_OK`。
   - **场景 B（5 域分治 ↔ 29 轴全身合一双向 `--strict` 热切）**：
     - `5 控制器 → whole_body_controller` 严格热切：验证交接 **29 个唯一位置接口**、相邻采样最大跳变 `< 0.01 rad`、验证待机继承广播急停及两步恢复后 `whole_body_controller` 全身 29 轴跟踪到位；
     - `whole_body_controller → 5 控制器` 严格切回：验证再次交接 **29 个唯一位置接口**、相邻采样最大跳变 `< 0.01 rad`、5 域恢复独立跟踪。
   - **场景 C（`backend:=mujoco` `mode:=single` 物理闭环）**：
     - 核实实际加载 `mujoco_ros2_control/MujocoSystemInterface`，`whole_body_controller` 认领 29 个位置接口；
     - 下发覆盖双腿（如 hip/knee）、腰部（waist_yaw）、双臂（shoulder/elbow）的全身协调非零目标，验证物理跟踪到位；
     - 运动中触发急停，验证锁存保持、新命令被拒（`reason_code=13`）、两步恢复后重新跟踪到位。
   - **场景 D（`backend:=gz` 展开检查）**：
     - 校验 `g1.urdf.xacro use_ros2_control:=true use_gazebo:=ign` 完整展开，含 29 轴与 `gz_ros2_control` 插件声明。
2. **额外实测 `demo_joint_stream.py`**：
   - 在 `robot:=g1 backend:=mock mode:=single` 下运行一次 `ros2 run unistackbot_demo demo_joint_stream.py --controller whole_body_controller --cmd-type joint_servo --hz 50 --duration 4 --amplitude 0.12`，确认 29 轴全身连续弧度流平滑往返且回位误差 `< 0.005 rad`。
3. **同步全仓现役文档**（4 款公开内置机型：`piper` / `stationlite` / `r1_pro` / `g1`，保持 0 断链与 `README.md` 受保护章节不变）：
   - `README.md`、`CLAUDE.md`、`test/README.md`
   - `unistackbot_bringup/README.md`、`unistackbot_description/README.md`、`unistackbot_sim_control/{mujoco,gazebo}/README.md`
   - `docs/guides/getting_started.md`、`docs/guides/sim2real_backend_guide.md`、`docs/architecture/interfaces/external_ros_api.md`
   - 纳入本任务单 `docs/architecture/plans/codex_p18_unitree_g1_humanoid_onboarding_task.md`，并在 `docs/architecture/plans/README.md` 保持 P17 `已通过审核`、将 P18 标为 `（待独立审核）`。

---

## 四、验收标准（全部实测并保留证据）

1. **架构红线复核**：
   - 框架核心零改动：`git diff --stat e349399..HEAD -- unistackbot_common unistackbot_algorithm unistackbot_algorithm_solvers unistackbot_hardware unistackbot_robot_system unistackbot_sim_control/core unistackbot_sim_control/mujoco/src unistackbot_sim_control/gazebo/src unistackbot_controller unistackbot_interface unistackbot_bringup/launch/robot.launch.py unistackbot_bringup/unistackbot_bringup/robot_config.py unistackbot_bringup/scripts unistackbot_description/CMakeLists.txt` 必须为空；
   - `unistackbot_description/humanoids/g1/LICENSE` 与 `README.md` 来源信息齐全；
   - 全仓 CMake 跨包 `../` 为 0；`robot.launch.py` 机型硬编码为 0；全仓 Markdown 断链为 **0**；`README.md` 环境/ARM64/CycloneDDS 三章节逐字节一致。
2. **双档独立前缀构建与单测**：
   - `/tmp/unistackbot_p18_pure`（20 包）与 `/tmp/unistackbot_p18_full`（21 包）退出码均为 0；
   - 硬件 6 包 + `unistackbot_robot_system` 共 14 份 `stderr.log` 全为 **0 字节**；
   - `robot_config` 单测 11/11 OK（含新增 `g1` 五源 29 轴对账）；`unified_controller_bindings`、`bus_registry`、`robot_system_multichannel`、`sim_channels` 全通。
3. **全量端到端验收**：
   - `bash test/run_all.sh`：**10 PASS / 0 FAIL**（含新增 `verify_g1_humanoid.sh`）；
   - `demo_joint_stream.py` 在 `g1` `whole_body_controller` 上实测通过。

---

## 五、提交要求

1. 按 3 笔本地提交落盘（仍在 `unistackbot_22.04` 分支）：
   - Commit 1：`feat(description): 导入精简版 Unitree G1 29-DoF 模型与三后端描述`
   - Commit 2：`feat(bringup): 新增 Unitree G1 5 域分治与 29 轴全身配置及五源对账单测`
   - Commit 3：`test(e2e): 新增 Unitree G1 双足人形全栈验收并同步全仓文档`
2. 保持 `git status --short` 为空，`dev`（`bc0ac3f`）与 `main`（`d225c39`）指针不变，**严禁执行 `git push`**。
3. 保留 `/tmp/unistackbot_p18_pure/`、`/tmp/unistackbot_p18_full/`、MCAP 落盘目录及全部验收日志供独立审核。
