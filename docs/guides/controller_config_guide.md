# 跨仓机器人配置手册

启动前先运行 `ros2 run unistackbot_bringup dump_robot_config.py --robot piper`。输出包含控制器参数、插件私有数据、限位和来源。它与 [robot.launch.py](../../unistackbot_bringup/launch/robot.launch.py) 共用[编译器](../../unistackbot_bringup/unistackbot_bringup/robot_config.py)，无需启动控制器或连接总线。

## 配置归属和合并

|维护方与文件|负责|不应写入|
|---|---|---|
|机器人团队，`unistackbot_robots` 的[机型清单](https://github.com/UniStackBot/unistackbot_robots/tree/unistackbot_22.04/unistackbot_description/robots) 下的 `<robot>/robot.yaml`|描述入口、资源、控制器、模式、预设引用|重复的 URDF 限位、现场地址|
|驱动团队，[机型硬件预设](https://github.com/UniStackBot/unistackbot_hardware/tree/unistackbot_22.04/bus/config/robots) 下的 `unistackbot_hardware/bus/config/robots/<robot>/<profile>.yaml`|总线、robot_system、单机差异、全后端软限位|控制器拓扑、未实现的标定字段|
|算法作者，[算法预设](../../unistackbot_builtin_plugins/config) 或插件包自己的 config 目录|插件名、注入策略、私有参数|总线和控制频率|
|框架团队，[运行预设](../../unistackbot_bringup/config/runtime)|频率、执行方式、监控、记录|机型名称、关节列表|
|部署人员，仓外 `overlay.yaml`|台架或现场差量|复制整份机型清单、改写 schema|

生效顺序从低到高为 **URDF → runtime 预设 → robot.yaml → 算法预设 → hardware → overlay → CLI**。各层只影响自己负责的字段。编译器先读清单与现场选择，再定位预设，用同一份 XML 提取硬限位并生成节点描述。覆盖字典递归合并，列表整体替换。最后校验有效值，CLI 也受门禁约束。`loaded_files` 记录配置来源及模型和 xacro 包含文件，同路径只列一次。

`robot:=` 发现 ament 资源 `unistackbot_robots` 下各包的 `robots/*/robot.yaml`，同名冲突拒绝启动。`config:=` 优先，直接指定仓外文件。相对路径以机型清单目录为准，`extends` 相对当前预设，命令行 `config` 和 `overlay` 相对工作目录。`package://包名/路径` 依次查 ament、`COLCON_PREFIX_PATH` / `CMAKE_PREFIX_PATH` / `AMENT_PREFIX_PATH` 的 share 目录、工作区源码。纯 CMake 包也可用。引用的 profile 可用 `extends` 继承同 schema 文件，循环会报错。

下表中 `[]` 表示列表，星号代替资源、组、控制器或模式的名字。编译器消费的字段通过生成的 ROS 参数、模型 XML 或私有文件传递给对应组件。

## unistackbot.robot/2

|路径|类型与默认值|校验和用途|消费者|
|---|---|---|---|
|schema / robot|字符串，必填|固定版本 / 非空机型名，与发现目录同名|编译器、Gazebo|
|description.sim / real|路径，按后端必填|mock、mujoco、gz 共用 sim，hardware/2 的 real 可回退 sim 几何，旧版需显式提供 RobotSystem|xacro、robot_state_publisher|
|groups.*|字符串[]，必填|非空，关节存在且不重复，顺序决定命令排列|UnifiedController|
|defaults.channel|字符串，position|position、velocity、effort|command_bindings|
|defaults.channels|字符串列表，可选|至少一个运动通道，可追加 stiffness、damping。同层与 channel 互斥，禁止重复|command_bindings|
|defaults.observations|字符串[]，位置和速度|position、velocity、effort 按此固定顺序按类展开，单位取自关节类型|observation_bindings|
|defaults.estop_policy|字符串，hold_position|另可选 zero_velocity、zero_effort、delegate_to_algorithm，需与部件及插件匹配|estop_policies|
|resource_overrides.*|字典，空|使用与 defaults 相同的字段，只覆盖指定资源|UnifiedController|
|sensors.*.interfaces|字符串[]，引用时必填|对应 ros2_control sensor 下的 state_interface 名|observation_bindings.interface|
|sensors.*.optional|布尔，false|缺接口时默认拒启，true 跳过缺少的项|编译器|
|sensors.*.kind / unit|字符串，raw / raw|position、velocity、effort、discrete、raw / rad、metre、rad_per_s、metre_per_s、nm、newton、count、raw|UnifiedController 观测绑定|
|controllers.*.groups|字符串[]，必填|引用已有组，同一控制器内资源不可重复|UnifiedController|
|controllers.*.observe_sensors|字符串[]，空|引用 sensors，附加到关节观测之后|UnifiedController|
|controllers.*.dt_s|正数，1/update_rate_hz|秒，显式值覆盖自动推导|AlgorithmRuntime|
|controllers.*.inline_rt_budget_us|整数，继承运行参数|逐控制器覆盖，共用活跃预算上限|UnifiedController|
|controllers.*.algorithm_config|预设文件路径，默认继承|优先于 by_controller 和 default|算法加载器|
|modes.*.active|字符串[]，必填|非空，活动控制器不得重复认领资源，其余自动待命|controller_manager spawner|
|modes.*.by_algorithm.*|字符串[]，默认沿用 active|按算法方案切换活跃集，见 Piper|spawner|
|profiles.runtime|字符串，默认 default|短名对应 runtime/ 下同名 YAML，也可给路径|编译器|
|profiles.hardware|字符串，可省略|按 robot 字段和短名查找机型硬件预设，也可给路径。显式指定必须存在|编译器|
|profiles.algorithms.*|文件路径或字典，必填|按 `algorithm_profile` 选择，缺省用 `algorithm_mode` 的 internal 或 external|算法加载器|
|profiles.algorithms.*.default / by_controller.*|路径 / 控制器到路径的映射|混用时按控制器优先，其余用 default，见 R1 Pro|算法加载器|
|runtime|字典，默认空|覆盖运行预设，字段见下表|编译器及各节点|

## unistackbot.hardware/2

`hardware_profile:=` 优先于清单的 `profiles.hardware`。解析使用清单的 `robot` 名称。

1. 路径或 `package://` URI 直接加载，找不到即拒启。含斜杠或以 `.yaml` 结尾的值视为路径。
2. 短名如 `default` 优先查 `package://unistackbot_bus/config/robots/<robot>/<profile>.yaml`，其次查清单同目录下的 `hardware/<profile>.yaml`。显式短名两处都缺失时，错误会列出两个候选位置。
3. 若清单未写、留空或为 null，且 CLI 未指定，按上述顺序尝试 default。两处均不存在时从空硬件配置开始，仍合并 `overlay.hardware`。已找到的文件若语法错误、版本不符或继承失败，直接报错。

`schema` 必须为 `unistackbot.hardware/2`。可选 `extends` 引用同版本文件，按字典递归合并，数组整体替换。拒绝循环、跨版本继承、重名键与未声明字段。相对路径按声明所在文件定位。下例保留 Piper 的物理地址，只调整端口和一个软限速。

```yaml
schema: unistackbot.hardware/2
extends: package://unistackbot_bus/config/robots/piper/default.yaml
buses:
  arm_can:
    endpoint: can1
limits:
  joint1:
    max_velocity: 0.5
```

### 总线段 buses.<名称>

每个名称在 XML 中成为一个独立 system 的名字，段的声明次序决定生成次序。只输出挂有轴或带 `board_layout_file` 的总线，完全没有可装配总线时拒绝。五份[内置接线示例](https://github.com/UniStackBot/unistackbot_hardware/tree/unistackbot_22.04/bus/config/robots)使用 CAN，段数依次为 Piper 1、xarm7 1、xarm7_dual 2、R1 Pro 4、G1 2。示例协议与地址须按实物复核。

|字段|类型、默认及校验|输出与消费位置|
|---|---|---|
|backend|必填，canfd、serial 或 udp|RawBusSpec.bus，RobotSystem 工厂键|
|endpoint|非空字符串，与 connection 必选其一|主站 endpoint|
|connection.peer_ip / peer_port / bind_port|仅 UDP，IPv4、1–65535 整数端口，bind_port 默认同 peer_port|拼接 peer_ip:peer_port:bind_port。bind_ip 不受支持|
|protocol / statemachine|可选非空字符串|段级默认键，通用装配器允许节点模板覆盖|
|command_timeout_s|可选正数，单位秒|缺省为 max(0.2, 10 / rate_hz)。命令断流时保持安全位置，速度和前馈力矩清零|
|timing_mode|默认 detached|time_grid、phase_lock、hardware_paced 为预留值，当前三主站拒绝以这些模式启动|
|rate_hz / wait_ready_s|正数 500 / 非负数 3|主站周期 / RobotSystem 等待秒数|
|baudrate / stale_cycles|可选正整数|通用装配器的串口波特率 / 反馈失鲜拍数|
|scheduling.thread_priority / cpu_affinity|可选整数|通用装配器写入 MasterConfig，由主站检查适用范围|
|feedback_timeout_s|UDP 正数，驱动默认 0.5|board_feedback_timeout_s|
|board_ctrl_words|UDP 四个 0–255 整数|逗号分隔的四个十六进制模式字|
|board_layout_file|UDP 可选路径或 package URI|解析为绝对路径，板卡装配器校验物理库存与逻辑槽位|
|export_bus_state|布尔，默认 false|RobotSystem 的总线状态接口|

现有 UDP 专用装配器使用自身的调度默认值。通用 scheduling、baudrate 和 stale_cycles 不应用于调整 UDP 泵，UDP 失鲜使用 feedback_timeout_s。开启 `export_bus_state` 后，状态资源以 `<ros2_control name>` 为前缀。对 `hardware/2` 自动生成的真机描述，前缀就是 `buses` 中的实例名。实例名为空时回退到后端键。

### 模板、增益与物理拓扑

|路径|类型、默认及校验|映射|
|---|---|---|
|device_profiles.*.protocol / statemachine|可选字符串，例如 dm4340 与 dm4340|通用节点协议和状态机|
|device_profiles.*.ratio / disabled_policy|非负有限数 / hold_position 或 stop|传动比与逐轴禁动保持策略|
|device_profiles.*.slot_kind|arm_head、wheel_drive、steer、lift|UDP 板卡槽位类型|
|device_profiles.*.gains|可选字典，kp、kd、pcl_kp、pcl_kd|前两项交 RobotSystem，后两项映射 slot_pcl_kp、slot_pcl_kd|
|gain_sets.*|上述四个增益名到数值列表，所有增益均须有限且非负|非空列长度必须等于引用部件的 joint_order 长度|
|parts.*.bus / profile|非空部件必填总线名 / 可选模板名|必须引用已存在的定义|
|parts.*.enabled|布尔，默认 true|false 时保留物理节点并强制 motion=false，显式 true 冲突拒启|
|parts.*.joint_order / gain_set|可选名称列表 / 增益表名|引用增益表必须提供顺序，恰好列出 joints 的全部键且无重复。省略顺序时按 YAML 声明排列|
|parts.*.joints.*|字典，全局关节名唯一|必须是几何 URDF 中的非固定关节|
|每轴 profile / motion|模板名 / 布尔|逐轴选择的模板优先于部件模板，运动默认继承 enabled|
|每轴 disabled_policy / ratio|同模板|覆盖选中模板|
|每轴 address.id / can_send_id / can_recv_id|0–255 / 两个 uint32，可写十六进制|node_id 和 CAN 收发 ID|
|每轴 address.slot_kind / slot_bus / slot_motor|类型同模板，两个 0–255 整数|覆盖槽类型，板卡装配时进一步检查物理组合及重叠|
|每轴 address.direction / rx_extra_sign|有限数，板卡要求 ±1|slot_direction / slot_rx_extra_sign|
|每轴 gains|与模板同名的增益字典|逐字段按轴值、gain_set、模板从高到低选择|
|每轴 limits / 顶层 limits.*|同下表|先合并逐轴限制，再以顶层同名字段覆盖，所有后端统一校验|

仅支持表中列出的参数。`adrc`、`current_limit_a`、`max_following_error_rad`、`safety_groups`、`zero_offsets` 等未实现字段会被拒绝。板卡配置示例见[六轴 UDP 环回](../../test/fixtures/real_udp_loopback/v2/board.yaml)。

### 软限位与真机生成

|路径|类型与默认值|校验和用途|消费者|
|---|---|---|---|
|schema / extends|固定版本必填 / 可选路径|例如 `package://unistackbot_bus/config/robots/piper/default.yaml`|编译器|
|limits.*.min / max|数值，URDF lower / upper|非连续关节缺值必须补齐，min < max，默认只收紧|内置插件|
|limits.*.max_velocity|正数，URDF velocity|缺失、无效且未补齐则拒启，有效硬限速不得放宽|内置插件|
|limits.*.max_effort|非负数，URDF effort 或 0|effort 通道使用，其他通道注入 0|外部适配器|
|limits.*.max_kp / max_kd|非负数，缺省无动态授权|对应 stiffness / damping 接口要求显式正上限，默认增益不得超过上限|编译器、硬件、外部适配器|
|limits.*.max_step_delta|正数，继承算法预设|按关节覆盖单拍步长|外部适配器|
|allow_exceed_urdf / limits.*.allow_exceed_urdf|布尔，false，逐轴优先|显式 true 允许超出硬范围，仍须有限且上下界有序。部署前须复核机械约束|编译器|
|xacro_args.*|标量字典，空|实机模型声明的 xacro 参数，控制后端选择由启动器保留|xacro|

`limits` 对所有后端生效。revolute 和 continuous 使用弧度，prismatic 使用米。连续轮没有位置硬挡，适配器需要有限的占位边界，编译器用 ±1e12，驱动轮采用 velocity 通道。`overlay.hardware.parts` 可按部件与关节覆盖，`overlay.hardware.limits` 可快捷收紧。最终有效值统一过 URDF 门禁。未写 max_velocity 时从 URDF 读取。

real 按 `real_description`、`description.real`、`description.sim` 顺序选择几何入口。编译器展开一次，移除旧控制块和 Gazebo 控制插件，按总线生成 RobotSystem。命令通道来自 defaults 和 resource_overrides，每轴同时提供 position、velocity、effort、feedback_valid 与 feedback_stamp_hi、feedback_stamp_lo。通过 `allow_legacy_motion_params=true` 使用编译后的逐轴 motion。禁动轴仍保留在物理拓扑，但 RobotSystem 不导出命令接口，部署时需同步调整活动控制器资源。自动生成仅覆盖关节；自定义传感器块应沿用旧版显式描述。

运行 `ros2 run unistackbot_bringup dump_robot_config.py --robot xarm7_dual --backend real` 审阅 buses、loaded_files、limits 和控制器绑定。该命令不打开设备。独立 C++ 加载器只读取 hardware/2，输出按序的 RawBusSpec，未提供 URDF 时传递显式 max_velocity、max_kp 和 max_kd。独立程序负责命令权限和限位执行。

### 按关节启用动态刚度和阻尼

在 robot/2 的 defaults 或 resource_overrides 中选择接口。逐轴 channel 或 channels 整体替换继承的选择。每轴至少保留一个 position、velocity 或 effort。控制器按列表顺序认领接口，急停策略仍按关节声明一次。

```yaml
resource_overrides:
  joint1:
    channels: [position, velocity, effort, stiffness, damping]
    estop_policy: hold_position
```

在对应 hardware/2 的 parts 下给同一关节设置默认增益与硬上限。下例仅展示字段位置，数值用于离线测试，实机需按电机、传动比与负载标定。

```yaml
parts:
  arm:
    bus: arm_can
    joints:
      joint1:
        gains: {kp: 20, kd: 2}
        limits: {max_kp: 40, max_kd: 4}
```

顶层 limits.joint1 可覆盖逐轴上限。启用的每个增益通道均须有有限正上限。kp、kd 未显式填写时可分别沿用 UDP 槽的 pcl_kp、pcl_kd。承重轴应预置经过验证的正保持增益，单有上限无法提供重力支撑。external_adapter_v1 将上限与相应 default_kp、default_kd 写入插件私有配置。外部适配器拒绝负值、NaN 和无穷大，正值超限时钳位，增益直接生效，不使用位置步长。插件省略增益时宿主保留上次参考。

mock 支持经过命令和状态延迟的增益回读，不模拟电机阻抗动力学。real 根据声明生成接口与 dynamic_gains 参数。独立 C++ 客户端须自行授权动态增益并设置上限。UDP 只有 PCL 模式编码增益，kp 与 kd 的量化单位分别为 0.5 和 0.05。达妙 MIT 的正刚度运行帧要求量化后的阻尼非零。mujoco、gz 的上游插件未提供这两个命令接口，配置编译器会拒绝启动。需要软件 PD 时可用 effort 通道实现。

### unistackbot.hardware/1 兼容

继续支持单一 RobotSystem 描述与 `bus.type`、`bus.endpoint`、`robot_system.export_bus_state`、`robot_system.disabled_hold_policy`、`xacro_args`、`limits`、`allow_exceed_urdf`。旧版必须提供含 RobotSystem 的 real 描述，禁动策略作为未显式声明 disabled_policy 的关节默认值。升级时把设备映射迁到 parts，并改用同版本继承。

## unistackbot.algorithm_profile/1

|路径|类型与默认值|校验和用途|消费者|
|---|---|---|---|
|schema / extends|固定版本必填 / 可选路径|同版本继承|编译器|
|algorithm|字符串，必填|内置短名、可信插件库绝对路径或路径加 `::导出名`|dlopen 加载器|
|limits_injection|枚举，none|none 原样传递 params；joint_position_v1 生成 unit、min、max、max_velocity；external_adapter_v1 生成 min_pos、max_pos、max_vel、max_effort、max_step_delta|编译器|
|params|字典，空|每个控制器只注入所认领关节。none 时插件须自行落实限位|插件 configure|
|params.otg.max_acceleration / max_jerk / max_target_jump|正数，内置预设 2 / 10 / 0.05|加速度、加加速度、目标跳变|joint_position_adapter|
|params.cmd_timeout_s|正数，0.25|断流超时秒数|external_algorithm_adapter|
|params.default_max_step_delta|正数，0.002|编译时展开为逐轴 max_step_delta，私有文件不留此键|编译器、external_algorithm_adapter|

## unistackbot.runtime/1

|路径|类型与默认值|校验和用途|消费者|
|---|---|---|---|
|schema / extends|固定版本必填 / 可选路径|自定义预设可继承 default.yaml|编译器|
|default_mode / default_backend|字符串，single / mock|已声明模式 / mock、mujoco、gz、real，CLI 优先|启动器|
|update_rate_hz|正整数，默认预设 500|控制周期基准|controller_manager|
|state_publish_rate_hz|数值，50|大于 0，不超过 500|UnifiedController|
|stream_default_ttl_ms|正整数，500|流式命令缺省有效期|UnifiedController|
|estop_topic|字符串，/robot/emergency_stop|广播急停订阅名|UnifiedController|
|health_source_mode|枚举，按后端|mock、real 默认 strict，物理仿真默认 derived_from_host_clock|UnifiedController|
|execution_mode|枚举，async_worker|另可选 inline_rt，须先验证插件实时性|AlgorithmRuntime|
|threading|可选字典|CM 保留核、worker 和落盘线程策略、按实例覆盖，见[宿主线程配置参考](../architecture/config_reference.md)|编译器、unistackbot_control_node（Mock / Real）、UnifiedController|
|async_output_timeout_ms|整数，0|异步输出看门狗。0 优先使用输出有效期，缺省取 50 ms 与 10 个算法周期中的较大值。正数指定毫秒数，-1 关闭超时锁存|UnifiedController|
|inline_rt_budget_us|非负整数，默认半个 dt_s|活跃 inline_rt 总预算不得超过 CM 周期 50%，分域须显式分摊|编译器、UnifiedController|
|inline_rt_max_consecutive_overruns|正整数，3|连续超时阈值|UnifiedController|
|inline_rt_overrun_policy|枚举，latch_hold|可选 warn_only|UnifiedController|
|flight_recorder.enabled / lock_memory|布尔，均 false|启用录制 / 请求锁内存|FlightRecorder|
|flight_recorder.capacity / post_trigger_frames|正整数 / 非负整数，4096 / 250|环容量和触发后帧数，debug_flight 预设为 2048 / 150|FlightRecorder|
|flight_recorder.output_dir|非空字符串，/tmp/unistackbot_flight_recorder|MCAP 文件目录|FlightRecorder|
|supervisor.enabled|布尔，false|debug_flight 开启，CLI use_supervisor 优先|启动器|
|supervisor.publish_hz|正数，50|状态汇聚频率|supervisor_node|
|supervisor.host_timeout_s / joint_state_timeout_s|正数，各 1 秒|映射为 host_silent_timeout_s / js_dropout_timeout_s|supervisor_node|

## 四个操作示例

### 1. 注册新机器人

在自己的 ament_cmake 描述包根目录复制一份已安装的示例，保留对原几何包的依赖，随后逐步换成自己的模型和分组。

```bash
mkdir -p robots
cp -r "$(ros2 pkg prefix --share unistackbot_description)/robots/piper" robots/lab_arm
sed -i -e 's/^robot: piper$/robot: lab_arm/' -e '/^  hardware: default$/d' robots/lab_arm/robot.yaml
ros2 run unistackbot_bringup dump_robot_config.py --config "$PWD/robots/lab_arm/robot.yaml"
```

新机型暂未配置硬件，因此示例删去显式短名。需要单机差量时，可在硬件仓新增 `bus/config/robots/lab_arm/default.yaml`，也可在仓外清单旁添加 `hardware/custom.yaml` 并用 `hardware_profile:=custom` 选择。

在 `ament_package()` 前加入以下两行，重新构建并加载工作区后用 `robot:=lab_arm` 启动。

```cmake
install(DIRECTORY robots DESTINATION share/${PROJECT_NAME})
ament_index_register_resource("unistackbot_robots")
```

### 2. 只给左臂挂载第三方 AlgorithmBase 插件

将绝对路径替换为已准入的库，按插件契约填写 params。其余域保留原方案。

```bash
cat >/tmp/left.yaml <<'YAML'
schema: unistackbot.algorithm_profile/1
algorithm: /opt/lab/lib/libarm.so
limits_injection: none
params: {gain: 1.0}
YAML
cat >/tmp/mixed.yaml <<'YAML'
profiles:
  algorithms:
    internal:
      by_controller: {left_arm_controller: /tmp/left.yaml}
YAML
ros2 run unistackbot_bringup dump_robot_config.py --robot r1_pro --mode split --overlay /tmp/mixed.yaml
```

### 3. 台架差量

overlay 直接写 robot/2 差量，可另用 `hardware` 和 `algorithms.<控制器名>` 修改硬件和算法预设。下面只降低第一轴限速并打开诊断。

```bash
cat >/tmp/site.yaml <<'YAML'
hardware:
  limits:
    joint1: {max_velocity: 0.5}
runtime:
  supervisor: {enabled: true, publish_hz: 20}
  flight_recorder: {enabled: true, capacity: 2048, post_trigger_frames: 150}
YAML
ros2 launch unistackbot_bringup robot.launch.py robot:=piper backend:=mock overlay:=/tmp/site.yaml
```

### 4. 审计预算和生成文件

```bash
echo 'runtime: {inline_rt_budget_us: 200}' >/tmp/split.yaml
ros2 run unistackbot_bringup dump_robot_config.py --robot g1 --mode split --runtime-profile inline_rt --overlay /tmp/split.yaml --format json
out=$(mktemp -d)
ros2 run unistackbot_bringup dump_robot_config.py --robot piper --output-dir "$out/params" > "$out/audit.yaml"
```

先核对 `loaded_files`、`active` 和 `validation`，再查 `controllers` 的 dt_s、`limits` 和 `private_configs`。G1 五个域各 200 微秒合计 1000 微秒。仅打印时私有路径是相对文件名。`--output-dir` 必须指向新目录，导出供插件准入使用的完整参数文件。审计不会加载插件或验证实机连通性。

## 旧清单

`unistackbot.robot/1` 仍可用 `config:=`，保留 `controllers_file`、`modes.<模式>.<算法>.active/inactive/overrides`、布尔 `runtime.supervisor` 和独立私有文件。参见 [UDP 环回](../../test/fixtures/real_udp_loopback/robot.yaml) 与[插件样板](../../templates/external_algorithm_plugin/test/robot.yaml)。旧版保留显式绑定和原有限位来源。迁移时先对照两个版本的控制器顺序、观测单位和急停策略，再切换到生成的参数。
