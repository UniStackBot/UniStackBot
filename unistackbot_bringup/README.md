# unistackbot_bringup

整机统一从 [robot.launch.py](launch/robot.launch.py) 启动。先构建并加载工作区，参见[环境与快速开始](../README.md)。

## 运行与切换

一次运行一个实例，切换后端前退出上一实例。

```bash
ros2 launch unistackbot_bringup robot.launch.py robot:=piper backend:=mock use_rviz:=false
ros2 launch unistackbot_bringup robot.launch.py robot:=piper backend:=mujoco
ros2 launch unistackbot_bringup robot.launch.py robot:=xarm7_dual mode:=split use_supervisor:=true
ros2 launch unistackbot_bringup robot.launch.py robot:=r1_pro mode:=single algorithm_mode:=external
ros2 launch unistackbot_bringup robot.launch.py robot:=g1 backend:=mock mode:=split use_supervisor:=true
```

默认不启动 RViz。需要可视化时指定 `use_rviz:=true`。在另一终端用 `ros2 run unistackbot_demo demo_host_client.py piper_controller state` 读取 Piper 内置宿主状态。

[G1 配置](https://github.com/UniStackBot/unistackbot_robots/tree/unistackbot_22.04/unistackbot_description/robots/g1) 省略 mode 时由 whole_body_controller 独占 29 轴。显式指定 `mode:=split` 启用五域。两种模式均可加 `algorithm_mode:=external` 接收位置直通参考。

## 配置

控制器统一注册为 `unistackbot_controller/UnifiedController`。实例名决定 `/<controller>/command` 与 `/<controller>/state` 前缀。用 `ros2 control list_controllers` 核对实际激活项。

由 `unistackbot_robots` 资源索引发现 robot/2 清单。模型仓管理模型和拓扑，硬件仓提供逐机型总线与软限位，主仓只维护[运行预设](config/runtime)和[内置算法预设](../unistackbot_builtin_plugins/config)。使用 `ros2 run unistackbot_bringup dump_robot_config.py --robot g1 --mode split` 核验生成结果。`runtime_profile`、`hardware_profile`、`algorithm_profile` 和 `overlay` 的优先级见[配置手册](../docs/guides/controller_config_guide.md)。

仓外产品可传入 `config:=/path/to/robot.yaml`。启动前由 [robot_config.py](unistackbot_bringup/robot_config.py) 合并并校验配置。命令行优先于清单，清单优先于控制器文件。使用 `backend:=real` 时 hardware/2 从几何 URDF 自动生成 RobotSystem，hardware/1 仍须提供显式硬件描述。详见[接口与配置手册](../docs/architecture/interfaces/external_ros_api.md)和[后端验证指南](../docs/guides/sim2real_backend_guide.md)。

`use_supervisor:=true` 启用整机监控，从 `/supervisor/alerts` 读取结果。部署前用 `ros2 run unistackbot_bringup dump_robot_config.py --robot piper --backend real` 审计配置。

在仓库根目录执行 `bash test/e2e/smoke_sim_control.sh`，检查 mock 控制、暂停与复位、夹爪联动、拒绝非法输入及宿主轨迹跟踪。
