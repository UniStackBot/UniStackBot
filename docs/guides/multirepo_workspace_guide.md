# 多仓工作区与算法交付

六个基础仓库并列放在工作区的 src 下。下表给出可独立安装的边界，编号也对应隔离构建的安装前缀。表中仅列内部依赖，ROS 包还需加载 Humble 和相应系统库。

| 编号 | 仓库 | 内容 | 必需上游 |
|---|---|---|---|
| 1 | unistackbot_common | common 实时组件与 contract ABI v6，纯 CMake | 无 |
| 2 | unistackbot_interfaces | unistackbot_interface 消息、服务及共享类型 | 1 |
| 3 | unistackbot_hardware | bus、protocol、statemachine、serial、canfd、udp_board | 1 |
| 4 | unistackbot_robots | description 和 moveit_config | 无 |
| 5 | UniStackBot | controller、builtin_plugins、robot_system、三仿真包、bringup、tool、demo、验收脚本 | 1、2、3，内置机型和仿真验收加载 4 |
| 6 | unistackbot_algorithms | algorithm 运动学库和 algorithm_solvers 参考实现 | 1 |
| 7+ | 团队自建 | [外部插件模板](../../templates/external_algorithm_plugin/README.md) | 编译依赖 1，准入和运行使用 5 |

完整构建含 22 个包。mos_compat 留在原单仓。仓 5 不加载仓 6 时可以完成十项验收。若需要 ee_state_broadcaster，在配置控制器前加载仓 6，或把 FK 提供方放入同一个 colcon 工作区。包组 `unistackbot_fk_providers` 让 colcon 先编译同工作区的提供方。CMake 探测到 FK 目标后自动启用广播器，另加 `-DBUILD_DEBUG_TOOLS=ON` 可构建 fk_tool。更改可选依赖时换用干净前缀，避免旧的插件索引残留。

## 用 vcstool 组装

六仓发布后使用[主仓清单](../../workspace.repos)。在空工作区执行下列命令，已装配工作区直接从构建开始。默认清单使用公开 HTTPS，无需 SSH 密钥。维护者配置 GitHub SSH 后可将下方下载命令中的两个文件名均换为 [workspace.ssh.repos](../../workspace.ssh.repos)，再运行 `vcs import src < workspace.ssh.repos`。两种方式任选一种。

```bash
mkdir -p ~/robot_ws/src
cd ~/robot_ws
source /opt/ros/humble/setup.bash
curl -fsSL https://raw.githubusercontent.com/UniStackBot/UniStackBot/unistackbot_22.04/workspace.repos -o workspace.repos
vcs import src < workspace.repos
colcon list --base-paths src
colcon build --base-paths src
source install/setup.bash
vcs export --exact src > workspace.lock.repos
```

## 独立验证五仓核心

即使本地已有算法仓，也可在只加载 Humble 的新终端从工作区根目录运行。使用 `--packages-ignore` 在解析依赖前排除 FK 提供方。仅使用 `--packages-skip` 会留下已发现的包组依赖，导致干净构建缺少 package.sh。

```bash
source /opt/ros/humble/setup.bash
out=$(mktemp -d)
colcon --log-base "$out/log" build --base-paths src --build-base "$out/build" --install-base "$out/install" \
  --packages-ignore unistackbot_algorithm unistackbot_algorithm_solvers
source "$out/install/setup.bash"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=77 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset CYCLONEDDS_URI
python3 -m unittest discover -s src/UniStackBot/unistackbot_bringup/test -v
bash src/UniStackBot/test/run_all.sh
```

## 业务插件交付

复制模板子目录到仓外，保留原仓父目录的 COLCON_IGNORE。先测纯 C++ 核心，再用 AlgorithmBase 的 onInit 和 onStep 适配宿主。配置层放置产品参数与宿主测试夹具。旧 include 路径 `unistackbot_algorithm/control/algorithm.hpp` 和 C++ 类型名保持不变。新的 CMake 目标为 `unistackbot_contract::unistackbot_contract`，旧 `find_package(unistackbot_algorithm_contract)` 仍可用。ControlAlgorithm 通过 AlgorithmBase 和 UNISTACKBOT_EXPORT_ALGORITHM 导出，运行时按名或绝对路径 dlopen 加载，IK、底盘和全身求解器保留各自原基类注册。

交付前用模板的 `test/run_qualify.sh` 调用 `qualify_algorithm_plugin --check-rt-safe`，保存异常输入、生命周期、墙钟和线程 CPU 时间、堆分配计数。要求测量段零分配且最大墙钟耗时小于预算的一半。然后从仓外清单启动 mock，验证跟踪、急停拒收、解除急停后仍保持、recover 后重新跟踪。详见[插件开发指南](writing_control_algorithm_plugin.md)。

## 验证配置发现

机器人仓安装 ament 资源 `unistackbot_robots`，硬件仓通过纯 CMake 安装 `share/unistackbot_bus/config/robots/<robot>/<profile>.yaml`，统一维护总线、RobotSystem 参数与软限位，算法包安装私有预设，主仓 bringup 负责运行预设。加载安装环境后用 `ros2 run unistackbot_bringup dump_robot_config.py --robot xarm7_dual --mode split` 查看 loaded_files，各前缀应指向本次构建。新增产品和逐字段说明见[跨仓配置手册](controller_config_guide.md)。

硬件仓的 [C++ 加载器](https://github.com/UniStackBot/unistackbot_hardware/blob/unistackbot_22.04/bus/include/unistackbot_bus/hardware_config.hpp) 与 bringup 共用 hardware/2。独立应用链接 unistackbot_bus 和对应驱动，构建环境需要 yaml-cpp。设备映射与优先级见[配置手册](controller_config_guide.md)。

## ABI v6 联合升级

先重建 common 和 contract，再重建硬件、主框架和仓外插件，清理旧前缀的插件搜索路径。检查运行时 ABI 常量为 6。strict 配置在关节与传感器上声明 feedback_valid、feedback_stamp_hi 和 feedback_stamp_lo。总线时限由硬件预设的 command_timeout_s 控制。详见[时间与实时性契约](../architecture/timing_and_time_contract.md)。
