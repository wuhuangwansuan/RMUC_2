#!/usr/bin/env python3
"""ROG-Map 独立节点启动文件（rog_map_node 包）。

用法：
    ros2 launch rog_map_node rog_map.launch.py
    ros2 launch rog_map_node rog_map.launch.py param_file:=/abs/path/to/rog_map.yaml
    ros2 launch rog_map_node rog_map.launch.py use_sim_time:=true namespace:=red_standard_robot1
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('rog_map_node')
    default_param_file = PathJoinSubstitution([pkg_share, 'config', 'rog_map.yaml'])

    param_file = LaunchConfiguration('param_file')
    param_namespace = LaunchConfiguration('param_namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    namespace = LaunchConfiguration('namespace')

    declared = [
        DeclareLaunchArgument(
            'param_file', default_value=default_param_file,
            description='ROG-Map yaml 参数文件（yaml-cpp 直接解析，非 ROS2 参数格式）'),
        DeclareLaunchArgument(
            'param_namespace', default_value='rog_map',
            description='yaml 内的顶层命名空间'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='仿真时必须设为 true，否则 odom_timeout 判断会失效'),
        DeclareLaunchArgument(
            'namespace', default_value='',
            description='节点命名空间（例如 red_standard_robot1），影响相对话题名'),
    ]

    rog_map_node = Node(
        package='rog_map_node',
        executable='rog_map_node',
        name='rog_map_node',
        namespace=namespace,
        output='screen',
        parameters=[{
            'param_file': param_file,
            'param_namespace': param_namespace,
            'use_sim_time': use_sim_time,
        }],
    )

    return LaunchDescription(declared + [rog_map_node])
