# P25 退役 stationlite 并接入 UFACTORY xArm 7

## 基线与约束

仅在 `unistackbot_22.04` 本地提交。模型仓旧租约为 `59bb70c50c1c695d3b9d11ae1447de0cb27b439d`，硬件、算法、主仓基线分别为 `063c90d`、`68253f7`、`b80213d`。common 和 interfaces 零变更。保留用户 README 定义和核心架构目标，环境安装、ARM64、CycloneDDS 共 5,551 字节原样保留。保留 P0–P24 历史任务单。框架核心和硬件 C++ 保持不变，硬件只改 `bus/test/test_hardware_config.cpp`。不推送，历史重写后禁止 fetch origin。

## 工作树替换

1. 模型仓删除 `unistackbot_description/arms/stationlite` 和 `unistackbot_description/robots/stationlite`。从 xArm-Developer/xarm_ros2 humble 导入 xArm 7 描述和实际使用的网格，从 google-deepmind/mujoco_menagerie 的 ufactory_xarm7 派生固定基座 MJCF。保留两份上游许可原文、来源 SHA、修改说明和限位表。以模型目录实附 BSD-3-Clause 为准，纠正初稿中的 Apache-2.0 标注。
2. 在 `arms/xarm7` 提供带 prefix、parent、origin 的七轴宏、单臂与双臂 xacro、控制接口和位置伺服 MJCF。双臂基座 y = ±0.35 m，左右各七轴，共用单臂网格。增加两份 robot/2 清单，单臂 xarm7_controller 与 xarm7_external_controller，双臂 left_arm_controller 与 right_arm_controller 分治或 dual_arm_controller 合一，默认 single。支持内部、外部算法及 mock、MuJoCo、Gazebo。
3. 硬件仓删除原机型配置。新增 hardware/2 单臂 arm_can 及双臂 left_can、right_can，500 Hz，优先级 90，can0/1 对应 CPU 2/3，按轴使用 dm4340 与 dm4310 示例协议，沿用 URDF 限位。离线测试覆盖五机型。
4. 算法仓删除 analytic_stationlite 的代码、测试、编译、注册和文档引用。保留 Piper 解析解、TRAC-IK、底盘运动学和双臂 DLS。
5. 主仓迁移配置单测及 verify_host_morphology_switch.sh。单臂验证运动、急停和恢复，双臂验证独立并发跟踪、双向 strict 热切、14 个接口所有权和位置连续性，两者均跑 mock 和 MuJoCo。同步各仓说明、CI 和计划索引。扫描四仓现役文件，排除任务单，单独报告受保护源码注释冲突。

## 验收与模型仓历史清理

先完成工作树替换提交与全量验证，再清理模型仓历史。所有日志保留在 `/tmp/unistackbot_p25_*`。

- 纯 CMake 清空 ROS 环境，硬件以 `-Werror` 构建并跑离线测试。独立构建核心 20 包和全量 22 包，硬件和 RobotSystem 的 14 份 stderr.log 为零字节。
- 配置测试对账 URDF、控制接口、MJCF、私有配置以及 real 双总线。RobotClient 8 项、核心 CTest 8 项和剩余算法单测通过。五机型三后端展开 15 次，mock 与 real 审计 10 次，MuJoCo 3.12 原生加载两个模型无告警。CycloneDDS 全量 E2E 10 项全部通过。
- 六仓 Markdown 相对链接无断链或越界，CI YAML 合法。六仓状态干净且 git fsck --full 通过。
- 在 `/tmp/unistackbot_stationlite_purge_backup/` 创建全引用 bundle、核验 SHA256 和 bundle，复制完整 .git，记录 refs 与 HEAD 树。仅在 `/tmp/unistackbot_stationlite_rewrite.git` 独立裸镜像用 index-filter 清除上述两个目录。清理备份引用、过期跟踪引用和 reflog，执行 aggressive GC。
- 镜像中 rev-list --all --objects 不含旧名，HEAD 树不变且 fsck 通过后才回灌。核验旧租约，删除本地 origin/unistackbot_22.04 跟踪引用，重复 GC 与门禁。报告完整 SHA、备份、日志和带显式旧租约的手动推送命令。
