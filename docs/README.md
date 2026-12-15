# UniStackBot 开发文档

第一次接触框架请从[外部开发者上手手册](guides/getting_started.md)开始。通用框架有 22 个包，五仓核心独立构建 20 个包。统一启动入口为 robot.launch.py。

| 我要做什么 | 阅读顺序 |
|---|---|
| 发送指令、查询状态 | [对外 ROS API 与配置规范](architecture/interfaces/external_ros_api.md) |
| 接入机型 | [模型导入](guides/robot_import_sop.md) → [UnifiedController 配置](guides/controller_config_guide.md) → [切换后端](guides/sim2real_backend_guide.md) |
| 组装多仓工作区 | [依赖与分层构建](guides/multirepo_workspace_guide.md) · [插件模板](../templates/external_algorithm_plugin/README.md) |
| 开发算法 | [ABI v5 插件](guides/writing_control_algorithm_plugin.md) · [IK 验证](guides/ik_validation_playbook.md) · [C++ 规范](guides/cpp_style_guide.md) |
| 部署验证 | [Linux RT](guides/linux_rt_guide.md) · [总线设计](https://github.com/UniStackBot/unistackbot_hardware/tree/unistackbot_22.04/docs/bus) · [测试索引](../test/README.md) |
| 理解框架 | [架构导航](architecture/README.md) · [任务单索引](architecture/plans/README.md) |

[跨仓配置与字段字典](guides/controller_config_guide.md)涵盖模型仓的 robot/2 拓扑、硬件仓的机型总线与软限位、算法、运行预设和现场覆盖。先用 `dump_robot_config.py` 核对限位与绑定。

[多总线硬件配置](guides/controller_config_guide.md)介绍 hardware/2、真机系统自动生成和旧版兼容。参见[UDP 纯几何环回](../test/fixtures/real_udp_loopback/v2/robot.yaml)。
