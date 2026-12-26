# SPDX-License-Identifier: Apache-2.0

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_decision(context):
    overrides = {
        key: ParameterValue(LaunchConfiguration(key), value_type=bool)
        for key in ('ignore_game_status', 'use_sim_time')
        if LaunchConfiguration(key).perform(context)
    }
    return [Node(
        package='pb2025_sentry_behavior', executable='rmul_3v3_decision_node',
        namespace=LaunchConfiguration('namespace'), output='screen',
        parameters=[LaunchConfiguration('params_file'), overrides],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
    )]


def generate_launch_description():
    config = os.path.join(get_package_share_directory('pb2025_sentry_behavior'),
                          'params', 'rmul_3v3_decision.yaml')
    driver = os.path.join(get_package_share_directory('rm_serial_driver'),
                          'launch', 'serial_driver.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('params_file', default_value=config),
        DeclareLaunchArgument('use_sim_time', default_value=''),
        DeclareLaunchArgument('ignore_game_status', default_value=''),
        DeclareLaunchArgument('log_level', default_value='info'),
        DeclareLaunchArgument('with_serial', default_value='false'),
        DeclareLaunchArgument('device_name', default_value=''),
        DeclareLaunchArgument('dry_run', default_value='false'),
        DeclareLaunchArgument('debug_raw_hex', default_value='false'),
        OpaqueFunction(function=launch_decision),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(driver),
            condition=IfCondition(LaunchConfiguration('with_serial')),
            launch_arguments={'require_motion_enable': 'true'}.items(),
        ),
    ])
