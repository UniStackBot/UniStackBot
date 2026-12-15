# Codex 任务单 P23-Fix：机型硬件与总线配置归口至 unistackbot_hardware 及 YAML 可读性收口

## 0. 背景与目标

P23 已完成 robot/2 声明式编译器和 10 条 E2E。原有三份独立总线模板未被机型引用，软限位分散在模型仓，部分硬件文件仅有空 limits。推送前统一配置归属，把压缩的 YAML 改成逐项可读的块状结构，保留所有拓扑语义和软限位数值。

## 1. 工作区与基线

在 `/home/work/project/git_project/UniStackBot/src/` 下的 `unistackbot_22.04` 分支执行。只允许硬件仓 `f1e5031`、模型仓 `073496d`、主仓 `723dac3` 各新增一笔本地提交。禁止 push、rebase、amend。保持 unistackbot_common `7a70413`、unistackbot_interfaces `1905127`、unistackbot_algorithms `68253f7` 及原单仓不变。

全六仓 C++ 业务源码、ABI、消息和服务字段、六个硬件包及 RobotSystem 逻辑保持零改动。硬件仓保持无 ROS 的纯 CMake 构建。主仓 README 的 Ubuntu 22.04、ARM64、CycloneDDS 三节共 5,551 字节必须逐字节一致。

## 2. 逐仓实施

### unistackbot_hardware

移除 bus 包配置下的 templates 目录及 canfd.yaml、serial.yaml、udp_board.yaml。保留 `install(DIRECTORY config DESTINATION share/${PROJECT_NAME})`。新增 `bus/config/robots/<robot>/default.yaml`，均为 `unistackbot.hardware/1`，用块状 YAML 明确 bus、robot_system、limits。

|机型|bus.type / endpoint|limits|
|---|---|---|
|piper|canfd / can0|空映射，沿用 URDF|
|stationlite|canfd / can0|左右臂各 6 轴 max_velocity 均为 3.0|
|r1_pro|canfd / can0|原有 24 轴 max_step_delta 全量原值，含 3 转向、3 驱动、双臂 14 轴、躯干 4 轴。驱动轮 max_velocity 为 30.0，步长 0.1|
|g1|udp / 127.0.0.1:39001:39002|空映射，沿用 URDF|

四份配置都指定 `export_bus_state: false` 和 `disabled_hold_policy: hold_position`。以注释标明真实后端示例端点可由现场 overlay 替换，限位作用于全部后端。仅允许空映射使用 `limits: {}`。更新 README 和相关 CI，说明同机型 udp.yaml、serial.yaml 可并列维护。

### unistackbot_robots

删除四款机型的 hardware 子目录。`unistackbot_description/robots/<robot>/` 只保留 robot.yaml，逐关节分行，description、groups、defaults、controllers、modes、profiles、runtime 等字典和数组全部块状缩进。保留 `profiles.hardware: default`，解析结果与基线完全一致。更新 README 和相关 CI，说明本仓只承载模型和拓扑。

### UniStackBot

升级 `unistackbot_bringup/unistackbot_bringup/robot_config.py`。CLI hardware_profile 优先于清单 profiles.hardware。

1. 显式路径或 package URI 直接交给 sources.profile，缺文件立即报错。
2. 不带斜杠且不以 .yaml 结尾的短名，先查 `package://unistackbot_bus/config/robots/<robot>/<profile>.yaml`，再查清单同目录的 `hardware/<profile>.yaml`。显式选择失败时 ValueError 列出两处路径。
3. 省略、空值或 null 且无 CLI 指定时尝试两处 default.yaml，两者都不存在则使用空硬件字典。最后合并 hw_patch。保留 robot/1 兼容。

更新 test_sources 和实机描述测试，检查清空环境下发现纯 CMake 包、合一配置字段、Piper 直接引用及 extends 改为 serial。覆盖四机型 loaded_files、模型仓无 hardware、仓外机型无硬件文件、当地 custom 短名兜底、显式 nonexistent 拒启。

更新配置字段手册、注册机型示例、extends、README、文档索引、入门、导入及多仓指南和 CI。任务单登记到计划索引，P23 与 P23-Fix 均标为待独立审核。

## 3. 验收与交付

保留 `/tmp/unistackbot_p23_fix_*` 下所有验收日志。

- 全六仓不得残留旧总线模板路径，历史 P23 原任务单除外。检查目录、块状 YAML、配置语义、受保护文件及三个只读仓基线。CMake 跨包上级路径、package.xml TODO、Markdown 断链与越界均为 0，六仓 CI YAML 语法有效。
- 清空 ROS 环境，纯 CMake 编译安装 common、contract、硬件六包和 builtin_plugins。stderr 为 0 B，`share/unistackbot_bus/config/robots/` 四款默认配置齐全且无旧模板目录。
- 核心五仓 20 包、完整六仓 22 包独立前缀构建退出码均为 0，硬件六包和 RobotSystem 共 14 份 stderr.log 全为 0 B。
- test_robot_config 全通过，test_robot_client 8/8、核心 CTest 8/8。执行四次 `ros2 run unistackbot_bringup dump_robot_config.py --robot <name>`，核验硬件配置来源。四机型三后端 xacro 展开 12/12。
- 以 CycloneDDS 执行 `bash /home/work/project/git_project/UniStackBot/src/UniStackBot/test/run_all.sh`，要求 10 PASS / 0 FAIL。
- 六仓 git status --short 为空，git fsck --full 全通过。报告附三仓完整提交 SHA 和日志路径，交由人工独立复审后推送。
