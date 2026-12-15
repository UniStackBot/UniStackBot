# Codex 任务单 P24：工程级多总线硬件配置 unistackbot.hardware/2、真机 ros2_control 自动生成与零 ROS C++ 加载器

## 0. 背景与交付

参考 mos_hal2.0 的 buses、device_profiles、gain_sets、parts 设计，将分散在真机 XML 中的多总线调度、型号模板、CAN ID、槽位、增益和运动权限统一到硬件仓的机型 YAML。独立硬件应用与 ROS 共用该文件。保留 hardware/1、robot/1 兼容路径，用纯几何 URDF 和 fake_board_daemon 实证自动生成的 RobotSystem 能完成闭环。

## 1. 工作区与变更边界

在 `/home/work/project/git_project/UniStackBot/src/` 的 `unistackbot_22.04` 分支本地提交。硬件仓从 f4e85fd 新增一笔，主仓从 e8d1574 新增一至两笔。禁止 push。保持 unistackbot_common 7a70413、unistackbot_interfaces 1905127、unistackbot_algorithms 68253f7、unistackbot_robots 59bb70c 全部零差异。

仅允许在 unistackbot_hardware/bus 新增 hardware_config.hpp、hardware_config.cpp 以及构建、包配置和测试。禁止修改 canfd_master、serial_master、udp_board_master、protocol、statemachine 和主仓所有 C++ 业务源码。六个硬件包保持无 ROS 的纯 CMake。禁止引入无消费方的字段，如 adrc、current_limit_a、max_following_error_rad、safety_groups、zero_offsets、bind_ip。

## 2. 硬件契约

顶层只允许 schema、extends、buses、device_profiles、gain_sets、parts、limits、allow_exceed_urdf、xacro_args。拒绝未知键、错误类型、循环和跨版本继承。extends 按同版本相对路径递归合并。

### buses.<bus_name>

- backend 必填，限 canfd、serial、udp。endpoint 与 UDP connection 二选一。connection 含 peer_ip、peer_port 和可选 bind_port，默认与 peer_port 相同，生成 `peer_ip:peer_port:bind_port`。
- protocol、statemachine 可选字符串。rate_hz 默认 500 且为正，wait_ready_s 默认 3 且非负。baudrate、stale_cycles 可选正整数。scheduling 含 thread_priority 和 cpu_affinity 整数。export_bus_state 默认 false。
- UDP 的 feedback_timeout_s 为正数，映射 board_feedback_timeout_s。board_ctrl_words 为四个 0–255 整数，输出逗号分隔的十六进制串。board_layout_file 支持路径或 package URI，解析为绝对路径。

### 模板、增益与部件

- device_profiles 仅支持 protocol、statemachine、非负有限 ratio、disabled_policy（hold_position 或 stop）、slot_kind（arm_head、wheel_drive、steer、lift）、gains（kp、kd、pcl_kp、pcl_kd）。PCL 键转换为 slot_pcl_kp、slot_pcl_kd。
- gain_sets 支持上述四列数值列表。引用时必须写 joint_order，各非空列长度严格等于轴数。
- parts 支持 enabled（默认 true）、bus、profile、gain_set、joint_order、joints。非空部件必须引用已有总线，顺序表必须恰好覆盖每个轴，省略时按 YAML 顺序，全局禁止关节重名。禁动部件保留物理拓扑，默认 motion=false，拒绝单轴显式放行。
- 每轴允许 profile、motion、disabled_policy、ratio、address、gains、limits。轴模板优先于部件模板。增益按轴值、增益表、模板从高到低。address.id 映射 node_id，id、slot_bus、slot_motor 取 0–255，can_send_id 和 can_recv_id 为 uint32。slot_kind 可覆盖模板，有限 direction、rx_extra_sign 映射 slot_direction、slot_rx_extra_sign。
- 每轴 limits 限 min、max、max_velocity、max_effort、max_step_delta、allow_exceed_urdf。顶层 limits 按关节覆盖，下游统一使用 URDF 硬限位门禁，支持现场 overlay.hardware.parts 和 overlay.hardware.limits。

## 3. 逐仓实施

### unistackbot_hardware

1. 安装头 `bus/include/unistackbot_bus/hardware_config.hpp` 只暴露 STL 与 master_base 类型。BusConfigEntry 含 string name 和 RawBusSpec raw，HardwareConfigDocument 含 vector<BusConfigEntry> buses。实现 `[[nodiscard]] bool loadHardwareConfigFile(const std::string & path, HardwareConfigDocument & out, std::string & error)`。校验上述契约并按总线、部件、轴顺序填充原始段和节点参数表，能交给 BusConfigurator 与 MasterBase::start。跳过无关节且无板卡库存的段，全部为空则拒绝。CMake 私有链接 yaml-cpp，配置导出 find_dependency，package.xml 声明依赖。启用 -Wall -Wextra -Wpedantic 和 CI -Werror。
2. 四份 `bus/config/robots/<robot>/default.yaml` 采用块状 YAML，注明接线示例与全后端软限位。StationLite 左右 can0/1 各 6 轴，500 Hz、优先级 90、核 2/3，前 3 轴 dm4340 后 3 轴 dm4310，ratio 1、hold_position，收发 ID 0x11–16 和 0x01–06，限速 3.0。Piper 单 can0，500 Hz、优先级 90、核 2，示例 dm4310 臂与夹爪，ID 1–7，接收 0x11–17，不覆写 URDF。R1 Pro 左右臂、躯干、底盘分别使用 can0–3，7+7+4+6 轴，驱动轮 stop，其余 hold_position，原 24 轴步长与三轮 30.0 限速原值保留。G1 双腿各 6、腰 3、双臂各 7，分腿和上身 CAN 总线，不覆写限位。
3. 在 scripts/test_offline.sh 运行 test_hardware_config，验证四机型逐段 defaultConfigureBus、UDP configureUdpBoard、BoardLayout、控制字和 PCL 增益。拒绝未知键、连接冲突、增益错长、跨部件重名、禁动冲突及继承循环，诊断不得为空。README 提供无 ROS 加载与启动示例。

### UniStackBot

1. 配置源支持两版硬件预设及同版本继承。校验所有物理关节在 URDF 中存在且为非固定关节。hardware/2 选择 real 时按 real_description、description.real、description.sim 顺序选择几何入口，移除仿真控制块及 Gazebo 控制插件。按总线生成独立 system，插件为 unistackbot_robot_system/RobotSystem，写齐段级参数和 allow_legacy_motion_params=true。逐轴命令依 defaults 和 resource_overrides，状态包括 position、velocity、effort、feedback_valid、feedback_stamp。填充实际地址、协议、增益、有效限速、motion、disabled_policy。旧版沿用显式 RobotSystem。dump_robot_config.py 在 real 给出总线名、后端、端点、关节数、限位与来源。
2. 测试覆盖四机型三仿真后端与 real 自动生成、多总线轴数、协议、CAN ID、驱动轮 velocity、增益优先级、禁动、UDP、现场覆盖及全部拒启边界。保留旧版回归。使用不含控制块的纯几何 URDF、hardware/2 UDP 配置、fake_board_daemon 和 backend:=real 实测跟踪、急停锁存、两步恢复。
3. 更新硬件配置字段手册、文档索引、快速上手、导入与多仓指南，注明兼容和未实现字段边界。计划索引中 P23、P23-Fix 已通过审核，P24 待独立审核。

## 4. 验收和交付

日志保留在 `/tmp/unistackbot_p24_*`。清空环境运行 build_standalone.sh 和 test_offline.sh，-Werror 下编译 stderr 为 0 B。独立构建五仓 20 包与六仓 22 包，均退出 0，硬件与 RobotSystem 的 14 份 stderr.log 为 0 B。robot_config 全通、RobotClient 8/8、核心 CTest 8/8。四款机型 mock 和 real 各做一次配置审计。启用 CycloneDDS 运行 `bash test/run_all.sh` 要求 10 PASS / 0 FAIL，含纯几何 UDP 回归。

复核四仓零差异、代码边界、六仓 CMake 无上级相对路径、package.xml 无 TODO、Markdown 断链与越界为 0、六份 CI YAML 合法、README 保护章节 5,551 字节原样保留。六仓工作树干净且 git fsck --full 通过。报告列出完整本地提交 SHA 与审核日志。
