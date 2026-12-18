"""Launch the same UnifiedController instances against the selected hardware."""
import os
from pathlib import Path
import tempfile

from unistackbot_bringup.robot_config import load_robot

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    def arg(key):
        return LaunchConfiguration(key).perform(context)

    tmp = tempfile.TemporaryDirectory(prefix='unistackbot_ctrl_')
    selected = load_robot(share, output_dir=tmp.name, **{key: arg(key) for key in (
        'runtime_profile', 'algorithm_profile', 'hardware_profile', 'overlay',
        'config', 'robot', 'backend', 'mode', 'algorithm_mode', 'algorithm',
        'state_publish_rate_hz', 'real_description', 'use_supervisor', 'execution_mode')})
    backend = selected.backend
    params_file = selected.write_parameters(tmp.name)
    description = selected.urdf_xml
    common = {'robot_description': ParameterValue(description, value_type=str), 'use_sim_time': backend in ('mujoco','gz')}
    nodes = [RegisterEventHandler(OnShutdown(on_shutdown=[
        OpaqueFunction(function=lambda _: tmp.cleanup())])),
        Node(package='robot_state_publisher', executable='robot_state_publisher', parameters=[common])]
    if backend == 'gz':
        world = Path(share('unistackbot_gazebo')) / 'worlds/empty_ign.world'
        model = Path(tmp.name) / 'model.urdf'
        model.write_text(description)
        nodes += [SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', os.pathsep.join(filter(None, [
            str(Path(share('unistackbot_description')).parent), os.getenv('IGN_GAZEBO_RESOURCE_PATH')]))),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(share('ros_gz_sim')) / 'launch/gz_sim.launch.py')),
                                     launch_arguments={'gz_args': f'-r -s {world}'}.items()),
            Node(package='ros_gz_sim', executable='create', arguments=['-file', str(model), '-name', selected.robot]),
            Node(package='ros_gz_bridge', executable='parameter_bridge',
                 arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'])]
    elif backend == 'mujoco':
        nodes.append(Node(package='mujoco_ros2_control', executable='ros2_control_node',
                          parameters=[common, str(params_file)], output='screen'))
    else:
        nodes.append(Node(package='unistackbot_bringup', executable='unistackbot_control_node',
                          parameters=[{'use_sim_time': False}, str(params_file)],
                          remappings=[('/controller_manager/robot_description', '/robot_description')],
                          output='screen'))
    for group, flags in [(['joint_state_broadcaster'] + selected.active, []), (selected.inactive, ['--inactive'])]:
        if group:
            nodes.append(Node(package='controller_manager', executable='spawner',
                              arguments=group + flags + ['--controller-manager-timeout', '60'], output='screen'))
    if selected.use_supervisor:
        nodes.append(Node(package='unistackbot_bringup', executable='supervisor_node',
                          parameters=[{'use_sim_time': common['use_sim_time'],
                                       'hosts': selected.active + selected.inactive, **selected.supervisor_params}]))
    if arg('use_rviz') == 'true':
        nodes.append(Node(package='rviz2', executable='rviz2', parameters=[{'use_sim_time': common['use_sim_time']}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value=''),
        DeclareLaunchArgument('config', default_value=''),
        DeclareLaunchArgument('backend', default_value='', choices=['','mock','mujoco','gz','real']),
        DeclareLaunchArgument('algorithm_mode', default_value='internal', choices=['internal','external']),
        DeclareLaunchArgument('algorithm', default_value=''),
        DeclareLaunchArgument('state_publish_rate_hz', default_value=''),
        DeclareLaunchArgument('mode', default_value=''),
        DeclareLaunchArgument('runtime_profile', default_value=''),
        DeclareLaunchArgument('hardware_profile', default_value=''),
        DeclareLaunchArgument('algorithm_profile', default_value=''),
        DeclareLaunchArgument('overlay', default_value=''),
        DeclareLaunchArgument('real_description', default_value=''),
        DeclareLaunchArgument('execution_mode', default_value='', choices=['', 'async_worker', 'inline_rt']),
        DeclareLaunchArgument('use_supervisor', default_value='', choices=['', 'true', 'false']),
        DeclareLaunchArgument('use_rviz', default_value='false', choices=['true','false']),
        OpaqueFunction(function=setup)])
