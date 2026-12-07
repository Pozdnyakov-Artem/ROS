"""Полоса -> стейт-машина -> защитный останов -> /cmd_vel; sim:=true поднимает симулятор."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('robocar_bringup'), 'config',
                          'robocar.yaml')
    use_sim_time = LaunchConfiguration('use_sim_time')
    actions = [
        DeclareLaunchArgument('config', default_value=config),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('sim', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
    ]
    try:
        sim_launch = os.path.join(get_package_share_directory('robot_bringup'), 'launch',
                                  'autorace_2026.launch.py')
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(sim_launch),
            launch_arguments={'rviz': LaunchConfiguration('rviz')}.items(),
            condition=IfCondition(LaunchConfiguration('sim'))))
    except LookupError:
        pass  # на роботе симулятора нет
    actions += [
        Node(package='lane_controller', executable='lane_controller', output='screen',
             parameters=[LaunchConfiguration('config'), {'use_sim_time': use_sim_time}],
             remappings=[('color/image', '/camera/image_raw'), ('cmd_vel', 'lane/cmd_vel')]),
        Node(package='robocar_mission', executable='mission', output='screen',
             parameters=[LaunchConfiguration('config'), {'use_sim_time': use_sim_time}]),
        Node(package='robocar_safety', executable='safety_gate', output='screen',
             parameters=[LaunchConfiguration('config'), {'use_sim_time': use_sim_time}]),
    ]
    return LaunchDescription(actions)
