# 编写进程内控制算法

从[仓外限速示例](../../templates/external_algorithm_plugin/README.md)开始。只需 C++17 和控制契约即可编写插件。示例的参数解析还需要 yaml-cpp。独立进程推理见[Python 客户端](../../unistackbot_demo/README.md)。

## 写一个位置跟随器

下面的 Follow 用于 mock 演示。实际产品还需做关节限位与输入范围检查。唯一必须实现的钩子是 onStep。

```cpp
#include <algorithm>

#include <unistackbot_contract/algorithm_base.hpp>
#include <unistackbot_contract/plugin_export.hpp>

using namespace unistackbot_algorithm;

class Follow : public AlgorithmBase
{
public:
	bool onInit(const InitContext & context, std::string &) override
	{
		capabilities.supports[unsigned(CommandType::kBodyTwist)] = false;
		capabilities.supports[unsigned(CommandType::kDirectReference)] = false;
		for (const auto mask : context.channel_masks)
		{
			if (mask != kChannelMaskPosition)
			{
				return false;
			}
		}
		return true;
	}

	void onStep(const StateView & state, const TargetView & target, CommandWriter & output) override
	{
		constexpr double kSpeedLimit = 0.1;
		for (std::size_t i = 0; i < state.size(); ++i)
		{
			const double delta = kSpeedLimit * state.dtS();
			const double error = target.jointTarget(i) - state.pos(i);
			output.setPosition(i, state.pos(i) + std::clamp(error, -delta, delta));
		}
	}
};
UNISTACKBOT_EXPORT_ALGORITHM(Follow, "follow")
```

- onInit 在配置期运行。读取 `ctx.config_path`，用 `ctx.findSensorIndex("imu/angular_velocity.x")` 缓存传感器下标，返回值等于 sensor_names.size() 表示未绑定。按实际能力关闭不用的命令。
- onActivate 可以拒绝不合规的实测锚点。onCommand 可进一步拒绝越限目标。先校验全帧，再更新内部状态。onDeactivate 释放资源。
- 每拍通过 hasPos、hasVel、hasEff 和 sensorValid 检查可用性，按下标读取 pos、vel、eff 和 sensorValue。jointTarget 按配置顺序映射资源名。直接参考通过 hasDirectRef 和 directRef 按资源、通道读取。六维速度通过 hasTwist 和 twist 读取。
- CommandWriter 只写授权通道。省略位置时保持已锁存值，省略速度或力矩时输出零。失鲜或停止时跳过 onStep，恢复后重新锚定。需要分阶段制动、计划回执或自定义停止逻辑的算法可直接实现 [ControlAlgorithm](https://github.com/UniStackBot/unistackbot_common/blob/unistackbot_22.04/unistackbot_contract/include/unistackbot_algorithm/control/algorithm.hpp) 的五个方法。
- AlgorithmBase 默认声明 rt_safe。任何不能满足实时约束的实现必须在 onInit 中设置 `capabilities.rt_safe = false`。所有视图仅在当前钩子内有效。

## 编译与发现

将示例保存为 follow.cpp，用以下 CMakeLists.txt 构建。将契约安装前缀传给 CMAKE_PREFIX_PATH。

```cmake
cmake_minimum_required(VERSION 3.18)
project(follow LANGUAGES CXX)
find_package(unistackbot_contract 6 CONFIG REQUIRED)
add_library(follow SHARED follow.cpp)
target_link_libraries(follow PRIVATE unistackbot_contract::unistackbot_contract)
install(TARGETS follow LIBRARY DESTINATION lib/unistackbot_plugins)
```

宿主与准入工具共用 dlopen 加载器。插件和宿主须使用兼容的 C++ 工具链及 ABI v6。导出入口使用 C 链接，返回描述符数组，版本不符时在创建实例前拒绝。创建和释放均由插件完成。共享库保留到进程退出，替换库后重启进程。

| algorithm 写法 | 用途 |
|---|---|
| `follow` | 按导出名查找 |
| `/opt/team/libfollow.so` | 指定仅导出一个算法的绝对路径 |
| `/opt/team/libteam.so::follow` | 指定多算法库及其中的名称 |

多插件示例见[内置导出文件](../../unistackbot_builtin_plugins/control_plugins/joint_position_plugins.cpp)。每个库只能定义一个导出入口。只使用可信插件路径，加载共享库时会执行其初始化代码。先搜索冒号分隔的 UNISTACKBOT_PLUGIN_PATH，再搜索 COLCON_PREFIX_PATH、AMENT_PREFIX_PATH、CMAKE_PREFIX_PATH 各前缀下的 lib/unistackbot_plugins，以及 LD_LIBRARY_PATH 派生的插件目录、程序和运行库相邻目录、LD_LIBRARY_PATH 本身。建议给每个算法分配唯一名称。

从六仓工作区根目录执行以下命令可独立构建运行时和准入工具。无需加载 ROS。

```bash
out=$(mktemp -d)
for pkg in unistackbot_common/unistackbot_common unistackbot_common/unistackbot_contract UniStackBot/unistackbot_builtin_plugins UniStackBot/unistackbot_controller; do
  args=()
  if [[ $pkg == */unistackbot_controller ]]; then args=(-DQUALIFY_ONLY=ON); fi
  cmake -S "src/$pkg" -B "$out/${pkg##*/}" -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$out/install" -DCMAKE_INSTALL_PREFIX="$out/install" "${args[@]}"
  cmake --build "$out/${pkg##*/}" -j2
  cmake --install "$out/${pkg##*/}"
done
"$out/install/lib/unistackbot_controller/qualify_algorithm_plugin" --plugin joint_position_adapter --host arm_controller --config src/UniStackBot/test/fixtures/real_udp_loopback/controllers.yaml --check-rt-safe
```

### ABI v6 的输入与实时承诺

旧插件需要用 v6 头文件重新编译。基类位于内联命名空间 `abi_v6`。不要缓存宿主传入的临时视图，配置时复制所需字段。

| 字段 | 含义 |
|---|---|
| `AlgorithmCapabilities::rt_safe` | 默认 false。声明 true 前须验证 activate、submit、step 的最坏路径，包括故障和恢复 |
| `AlgorithmConfig::command_channel_masks` | 与去重后的 command_resources 等长。位置、速度、力矩、刚度、阻尼分别占位 0、1、2、4、5，五通道掩码为 `0x37`。位 3 保留，不是关节通道 |
| `ObservationBinding::interface_name` | 实际接口名，如 position、angular_velocity.x。与 resource 合成完整路径 |
| `CycleInput::actual_dt_s` | 相邻两次执行起点的单调时钟间隔，首拍或间隔非正时回退到 dt_s |
| `CycleInput::step_deadline_ns` | 周期起点加预算的绝对单调时间，单位 ns。0 表示无预算 |
| `CycleInput::mode_epoch` | 上一有效输出的 output_epoch，初始为 0 |

默认 `async_worker` 由工作线程串行调用插件。`inline_rt` 在控制更新线程中直接执行当前观测，返回的参考在同一次 update 写入。只有 configure 可动态分配。实时插件在 activate（含恢复重锚）、submit、step 中禁止堆分配、等待互斥锁、日志和阻塞 I/O。规划命令依赖带锁账本，内联模式拒绝此类请求。时限在调用返回后检查，不能抢占卡死的插件。

| kStop 握手阶段 | state | output_class | 要求 |
|---|---|---|---|
| 正在制动 | kStopping | kBraking | 丢弃旧目标，逐拍输出制动参考 |
| 已稳定 | kHolding | kHolding | 保持安全参考，已静止的算法可以直接进入此阶段 |
| 恢复 | 由新锚点决定 | 按新状态填写 | 接受对应代次的 kResume 后，activate 从最新有效实测值重锚，不重放旧目标 |

选择 `delegate_to_algorithm` 时，宿主只采纳匹配停止代次的非普通输出。上面的 Follow 示例只适合位置跟踪演示，不提供动态制动。预算、连续阈值、告警与锁存见[宿主执行模式](../architecture/interfaces/external_ros_api.md#执行模式与超时保护)。

## 通过外部进程提供参考

`external_algorithm_adapter` 在宿主内将 ROS 名称解析后的参考交给 ABI v6。外部节点订阅 `/<controller>/state`，按观测绑定行读取 `observation_values`、有效位和时间戳。一个资源可以有多行，须按配置辨别位置、速度及传感器分量。

向 `/<controller>/command` 发布类型 12。每个 `direct_refs` 元素包含资源名、通道（0 位置、1 速度、2 力矩）、标量元素号 0、有限值及 `feedforward` 标志。同一帧每个接口只能出现一次。反馈和前馈参考都受相同的幅值与步长约束。配置在 `joints.<resource>` 下声明 `min_pos`、`max_pos`、`max_vel`、`max_effort` 和 `max_step_delta`。随仓 Piper 示例认领位置接口，力矩限值为零。

流式时间戳缺省使用宿主单调时钟，TTL 缺省使用 `stream_default_ttl_ms`（500 ms）。`cmd_timeout_s` 独立控制断流后的保持，超时后须收到新目标才继续运动。失鲜保护另需有效观测并调用 recover。源代码示例见 [demo_external_algorithm.py](../../unistackbot_demo/scripts/demo_external_algorithm.py)。

## 算法插件上线前 4 关准入流程

构建并加载工作区后，在仓库根目录执行。工具通过 dlopen 加载插件，在独立进程内使用模拟观测，无需启动硬件。只加载可信插件。

```bash
out=$(mktemp -d)
ros2 run unistackbot_bringup dump_robot_config.py --robot piper --output-dir "$out/params" >"$out/audit.yaml"
ros2 run unistackbot_controller qualify_algorithm_plugin \
  --plugin joint_position_adapter --config "$out/params/controllers.yaml" \
  --host piper_controller --cycles 5000 --budget-us 1000 --check-rt-safe
```

替换插件名和宿主即可复用同一配置，例如 `external_algorithm_adapter` 与 `piper_external_controller`。私有文件相对 controllers.yaml 所在目录解析，也支持 package URI。通用运动探针要求每个资源有位置观测，并支持 JointServo 或 DirectReference。自定义指令族需增加对应运动探针，缺少可测试的运动路径时准入失败。

1. **契约和异常输入**。检查 ABI v6、能力位、非法命令、NaN 和 Inf 输入、参考数量及通道路由。过期 TTL 在共享的 Runtime 准入检查处拒绝。
2. **生命周期**。从非零实测位开始，无目标运行 200 拍。合法指令必须产生运动。检查 kStop 事务回显和停稳，kResume 重锚后再检查 200 拍，并在运动时注入 100 拍失鲜，最后检查有界退出。无新参考时沿用上次宿主指令。
3. **实时确定性**。inline_rt 必须带 `--check-rt-safe`，要求插件声明 rt_safe，测量线程在 activate、submit、step 中的 C++ new 计数为零。该钩子不覆盖直接 malloc 或其他线程。输出墙钟与线程 CPU 微秒分位数，最大墙钟须小于预算的一半。默认预算为 dt_s 的 50%。前三关由 CLI 执行，失败返回 1。
4. **目标机复验**。按[工具说明](../../unistackbot_tool/README.md)运行只读体检，叠加生产负载后复测，使用实机 MCAP 核对周期抖动和执行余量。若 wall_us 明显高于 cpu_us，检查调度、抢占和等待。二者同时偏高时检查算法计算量。单次样本无法证明最坏情况上界。
