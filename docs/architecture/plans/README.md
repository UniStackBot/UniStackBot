# 当前执行

| 顺序 | 文件 | 职责 |
|---|---|---|
| 本仓优先 | [Codex 本仓整理任务单](codex_repo_cleanup_and_ulog_task.md) | 保持 `ulog`（完整回退 `mos_log`）、移除内置 `mos_p20` URDF/meshes 及 dirty 保护与验证（已通过审核） |
| 全分支历史清除 | [Codex 全分支历史清除任务单](codex_all_branches_history_purge_task.md) | 全分支核验 `ulog` 并隔离重写历史彻底抹除 MOS URDF/STL、`dev`/`StationPro` 补齐提交、零触碰 `unistackbot` dirty 工作区（已通过审核） |
| 分支精简收口 | [Codex 分支精简任务单](codex_branch_consolidation_task.md) | 打旧基线归档 Tag、按 6 批次整洁提交工作区并精简为 `main` / `dev` / `unistackbot_22.04` 三分支（已通过审核） |
| P0 架构边界收口 | [Codex P0 框架/产品边界任务单](codex_p0_framework_product_boundary_task.md) | 确立 19 纯通用框架包 + 1 产品示范包 `mos_compat` 单向边界，迁出 bringup/solvers 中全部 MOS 资产，恢复原生包发现并归档旧 RC-00R 计划（已通过审核） |
| P1-A 包依赖规范化 | [Codex P1-A 包依赖规范化任务单](codex_p1a_package_deps_task.md) | 将 `unistackbot_common` 升格为零 ROS 纯 CMake 包导出 `ruckig`，清零全仓跨包 `../` 直引与反向依赖（已通过审核） |
| P2-A1 ABI v3 与多形态宿主 | [Codex P2-A1 任务单](codex_p2a1_abi_v3_and_universal_host_task.md) | 落地运行期可配置容量（POD Span + Slot Arena，ABI v3）、多通道命令、非关节传感器观测与 `health_source_mode`（已通过审核） |
| P2-A2 Sim2Real 同构与双闭环 | [Codex P2-A2 任务单](codex_p2a2_sim2real_parity_and_demos_task.md) | 升级 `SimControlHardware` 健康/多通道/延迟失鲜注入，落地 `robot.launch.py` 与 `piper` Sim2Real + 双臂 分开/合一热切闭环（已通过审核） |
| P2-B + P3 最终收口 | [Codex P2-B + P3 任务单](codex_p2b_p3_final_convergence_task.md) | 补齐 `RobotSystem` 三主站注册与硬件单测、增强 `rt_tune`/`ulog` 并新增 `rt_stats`/`rt_filter`、升级 MCAP 录制与开发者主文档（已通过审核） |
| P4 统一入口与内外算法接入 | [Codex P4 任务单](codex_p4_unified_entrypoint_and_algorithm_access_task.md) | 唯一入口 `robot.launch.py`、ABI v4 + `InterfaceReference.msg` + `observation_values`、`external_algorithm_adapter`、整机/单宿主急停预留接口与内外热切（已通过审核） |
| P5 配置标准化与对外接口总文档 | [Codex P5 任务单](codex_p5_config_schema_and_external_api_doc_task.md) | 落地 `robots/<robot>/robot.yaml` 分层配置（覆盖内置机型与外部 `config:=`）、消除 `robot.launch.py` 机型硬编码，并整理权威 [对外 ROS 接口手册](../interfaces/external_ros_api.md)（已通过审核） |
| P6 急停执行与真机环回闭环 | [Codex P6 任务单](codex_p6_estop_execution_and_real_loopback_task.md) | 落地 `UnifiedController` 逐资源不断使能急停执行（手臂停当前位拒收新控 + 两步恢复）与 `RobotSystem` UDP 环回 `backend:=real` 端到端闭环验收（已通过审核） |
| P7 RobotSystem 协议中立化与多通道 | [Codex P7 任务单](codex_p7_robot_system_neutral_multichannel_task.md) | 将 UDP 板卡槽位/库存装配下沉回 `udp_board_master`，净化 `RobotSystem` 并支持 URDF 声明的 `position`/`velocity`/`effort` 多通道命令接口与形态无关门控（已通过审核） |
| P8 1kHz RT 内存黑匣子（MCAP） | [Codex P8 任务单](codex_p8_rt_mcap_flight_recorder_task.md) | 在 `unistackbot_common` 实现零 ROS 双环原子切换 RT 黑匣子与标准 MCAP v0 写入器，接入 `UnifiedController` 支持急停/保护自动抓窗与手动服务落盘（已通过审核） |
| P9 R1 Pro 24 轴多形态全栈验证 | [Codex P9 任务单](codex_p9_r1_pro_multimorphology_task.md) | 从仓内历史恢复精简版 XHT R1 Pro（24 轴轮式双臂），补齐 mock/MuJoCo/Gazebo 全 24 轴，零改动框架核心验证 4 宿主并发 ↔ 全身合一热切、混通道与混合急停（已通过审核） |
| P10 整机健康聚合 supervisor | [Codex P10 任务单](codex_p10_supervisor_health_aggregation_task.md) | 升级 `supervisor_node` 聚合多宿主/设备失鲜/总线健康至 `/supervisor/alerts`，以零硬编码接入 `robot.launch.py` 与 `robot.yaml`（已通过审核） |
| P11 交换原语统一、ABI v5 与 inline_rt | [Codex P11 任务单](codex_p11_common_exchange_abi_v5_inline_rt_task.md) | 实时交换原语统一归口 `unistackbot_common`（`SpscSlotExchange` + `SpscSlotQueue`），受控演进 ABI v5 解决外部算法 5 项痛点，剥离零 ROS `AlgorithmRuntime` 并落地 `inline_rt` 与三级超时保护（已通过审核） |
| P12 Linux RT 防护、机台体检与插件准入 | [Codex P12 任务单](codex_p12_linux_rt_hardening_and_plugin_qualify_task.md) | 落地 `inline_rt` 默认 50% 预算与多宿主静态校验、自动锁页与双时钟归因、`rt_tune` 显式 `sched_rt_runtime_us` 开关、`rt_machine_check.py` 机台体检与 `qualify_algorithm_plugin` 外部插件准入工具（已通过审核） |
| P13 RobotSystem 传感器、MuJoCo 与硬件零告警 | [Codex P13 任务单](codex_p13_robot_system_sensors_arm7_mujoco_task.md) | 补齐 `RobotSystem` 非关节 `<sensor>` 接口导出、当时的七轴模型仿真闭环并清零硬件层编译告警与 `DynamicSpLatest` 遗留引用（已通过审核） |
| P14 旧控制链做减法与双轨收口 | [Codex P14 任务单](codex_p14_legacy_chain_retirement_task.md) | 收口唯一入口 `robot.launch.py` 与 `config/robots/`，退役 4 个旧流派控制器与残留空壳目录并将 `smoke_sim_control.sh` 迁至统一入口（已通过审核） |
| P15 脚本整理、外部上手文档与 MOS 旧文档清理 | [Codex P15 任务单](codex_p15_scripts_onboarding_docs_cleanup_task.md) | 重组 `test/`（`run_all.sh` + `e2e/` + `bench/`）与 `unistackbot_demo/`，按方案 B 彻底删除 `docs/` 中 MOS 与旧 D0-D3 历史文档，新增外部开发者上手手册 `docs/guides/getting_started.md` 并实现全仓 Markdown 断链清零（已通过审核） |
| P16 UnifiedController 重命名与连续弧度流示例 | [Codex P16 任务单](codex_p16_unified_controller_rename_and_joint_stream_demo_task.md) | 统一控制器正式定名为 `UnifiedController`，全部内置机型与测试夹具实例名统一改为经典 ROS `*_controller` 命名，新增基于统一控制器的连续弧度关节流示例 `demo_joint_stream.py` 并全仓同步文档（已通过审核） |
| P17 清除内部原型与历史（方案 B） | [Codex P17 任务单](codex_p17_purge_arm7_test_and_history_task.md) | 从工作树移除内部原型模型/配置/测试并同步文档与 9/9 E2E 回归，再在独立裸镜像中彻底重写 `unistackbot_22.04`、`dev` 与 `archive/v0.2-multirobot-dev` 历史抹除原型资产（已通过审核） |
| P18 Unitree G1 29-DoF 双足人形全栈导入 | [Codex P18 任务单](codex_p18_unitree_g1_humanoid_onboarding_task.md) | 按零改动框架核心原则导入开源双足人形 Unitree G1（29 DoF，BSD-3-Clause），落地 `humanoids/g1/` 与 `config/robots/g1/`，验证 5 域分治 ↔ 29 轴全身热切、急停、黑匣子、`supervisor` 与 MuJoCo 物理闭环（已通过审核） |
| P19 多仓包解耦、标准插件模板与六前缀物理隔离验收 | [Codex P19 任务单](codex_p19_multirepo_package_decoupling_and_staging_task.md) | 抽离零 ROS `unistackbot_contract` 与轻量 `unistackbot_builtin_plugins`，切断主框架/接口对 KDL 与求解器的耦合，落地外部算法插件标准模板与 `workspace.repos.example`，并通过 6 个隔离安装前缀 + 10/10 E2E 验证 100% 物理拆仓就绪（已通过审核） |
| P20 本地六仓物理拆分与多仓工作区全栈联调 | [Codex P20 任务单](codex_p20_physical_six_repo_split_task.md) | 将 P19 验通的 22 个纯通用框架包正式拆分落盘至 `/home/work/project/git_project/UniStackBot/src/` 下 6 个独立 Git 仓库（统一分支 `unistackbot_22.04`），配置真实 `workspace.repos`，完成单工作区 `colcon build`、零 ROS 独立构建与 10/10 E2E 全栈验收（已通过审核） |
| P21 六仓开源化加固（P0 + P1 + 接口仓扁平化） | [Codex P21 任务单](codex_p21_six_repo_oss_hardening_task.md) | 将 `unistackbot_interfaces` 扁平化为单层 ROS 包、`workspace.repos` 切换匿名 HTTPS 并补 SSH 版、清零 22 个 `package.xml` 的 `TODO`、将 `unistackbot_hardware` 6 包升格为 100% 零 ROS 纯 CMake 并为全部 6 仓补齐 GitHub Actions CI（已通过审核） |
| P22 外部算法减负：`AlgorithmBase`、纯 `dlopen` 导出与 Python `RobotClient` | [Codex P22 任务单](codex_p22_algorithm_base_dlopen_and_robot_client_task.md) | 在 `unistackbot_contract` 新增纯 C 导出宏 `UNISTACKBOT_EXPORT_ALGORITHM` 与零分配托管基类 `AlgorithmBase`，全面切换纯 `dlopen` 加载（消灭算法插件侧 `pluginlib`/`plugin.xml` 并让 `qualify_algorithm_plugin` 零 ROS），并在 `unistackbot_demo` 提供极薄 Python `RobotClient` 客户端（已通过审核） |
| P23 跨仓四层声明式配置体系与权威字段字典 | [Codex P23 任务单](codex_p23_cross_repo_declarative_config_task.md) | 落地跨仓声明式配置编译器（`unistackbot.robot/2`、URDF 单源限位与软限位收紧门禁、纯 CMake 3 级 `package://` 解析、`ament_index` 自动跨仓发现、`dump_robot_config.py`），将 4 款机型精简配置迁入 `unistackbot_robots` 实现主框架仓 0 机型配置，并补齐完整配置字段手册（已通过审核） |
| P23-Fix 机型硬件与总线配置归口 | [Codex P23-Fix 任务单](codex_p23_fix_hardware_robot_config_consolidation_task.md) | 按机型合并总线与软限位，统一块状 YAML，支持仓外硬件预设兜底与省略（已通过审核） |
| P24 多总线硬件配置与独立加载器 | [Codex P24 任务单](codex_p24_hardware_v2_bus_schema_and_loader_task.md) | hardware/2 多总线编译、真机 RobotSystem 自动生成、纯几何 UDP 闭环和零 ROS C++ 加载器（已通过审核） |
| P25 xArm 7 单双臂接入 | [Codex P25 任务单](codex_p25_purge_%73tationlite_and_onboard_xarm7_task.md) | 清理旧模型与历史资产，验证七轴单臂及十四轴双臂（待独立审核） |

本目录保留 P0–P25（含 P23-Fix） 执行任务单；更早历史记录可通过 Git 提交历史追溯。
