# 仓外限速关节插件

此示例用 Piper mock 演示一个独立的 C++ 算法包。复制本目录即可，父目录的 COLCON_IGNORE 留在原处。团队建仓后也可以用 `git clone "$PLUGIN_URL" "$ws/src/external_algorithm_plugin"` 代替复制。

## 构建并验证

从 UniStackBot 仓库根目录运行。指定已构建的通用工作区 setup 文件，或先按多仓指南加载前缀 1 至 5。核心测试只需要 CMake 和 C++17 编译器。

```bash
ws=$(mktemp -d /tmp/servo_ws.XXXXXX)
mkdir -p "$ws/src"
cp -r templates/external_algorithm_plugin "$ws/src/"
cd "$ws"
pkg="$ws/src/external_algorithm_plugin"
env -i HOME="$HOME" PATH=/usr/bin:/bin cmake -S "$pkg" -B core_build -DCORE_ONLY=ON
cmake --build core_build
ctest --test-dir core_build --output-on-failure

# 若尚未加载框架，请将此路径改为实际安装位置
source /path/to/framework/install/setup.bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
bash "$pkg/test/run_qualify.sh"
```

三关检查异常输入、生命周期与实时开销。要求 `heap_calls=0` 和 `margin_2x=PASS`。默认预算由控制周期决定。部署前在目标机重新测试。

## 挂载到 UnifiedController

终端 A 运行下列命令。测试清单使用已安装的 Piper 描述，插件及参数都来自仓外。

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=78
ros2 launch unistackbot_bringup robot.launch.py config:="$pkg/test/robot.yaml" backend:=mock
```

终端 B 进入相同的临时工作区，加载同一框架和插件环境。按配置顺序一次发送七个完整目标。先观察位置，再验证锁存期间拒收和两步恢复。

```bash
source /path/to/framework/install/setup.bash
source install/local_setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=78
client=(ros2 run unistackbot_demo demo_host_client.py example_controller)
"${client[@]}" stream joint1=0.1 joint2=0.05 joint3=-0.05 joint4=0.03 joint5=0.04 joint6=-0.05 gripper=0.02
"${client[@]}" state
"${client[@]}" estop
# 预期拒收，reason_code=13
"${client[@]}" submit joint1=0 joint2=0 joint3=0 joint4=0 joint5=0 joint6=0 gripper=0
ros2 service call /example_controller/emergency_stop unistackbot_interface/srv/EmergencyStop '{enable: false}'
"${client[@]}" recover
"${client[@]}" stream joint1=0 joint2=0 joint3=0 joint4=0 joint5=0 joint6=0 gripper=0
"${client[@]}" state
```

## 替换算法

1. [core](core/servo.hpp) 负责有限值、行程判断与速度限制。每拍按实际周期和配置周期中的较小值限制位移，速度单位为 rad/s 或 m/s。
2. [adapter](adapter/plugin.cpp) 在 configure 期加载[默认参数](config/default_params.yaml)并建立位置观测索引。失鲜后保持，恢复时从实测位置重新锚定。该示例收到完整目标后持续向目标靠近，未实现独立的流式断流看门狗，仅用于仿真。
3. 修改[注册表](adapter/plugin.xml)、[控制器参数](test/controllers.yaml)、[清单](test/robot.yaml)和[准入脚本](test/run_qualify.sh)，使类名、短名、轴序和限位对应新产品。插件基包用 unistackbot_contract，C++ 基类仍为 unistackbot_algorithm::ControlAlgorithm。
