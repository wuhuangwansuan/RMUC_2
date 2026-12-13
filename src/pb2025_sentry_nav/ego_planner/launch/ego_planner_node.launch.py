#!/usr/bin/env python3
"""EGO-planner（rog_map 进程内建图）最小启动文件。

- ego_planner_node：FSM + B 样条优化，地图来自进程内 rog_map::ROGMap
- ego_path_publisher：把 planning/bspline 采样成 nav_msgs/Path（3D 路径）

注意：
1. 不要再同时启动 rog_map_node，否则会有两份地图。
2. EGO 内部使用系统时钟（rclcpp::Clock），use_sim_time 保持 false 最稳。
3. odom_topic 必须与 rog_map.yaml 的 ros_callback/odom_topic 一致。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_param_file = os.path.join(
        get_package_share_directory('rog_map_node'), 'config', 'rog_map.yaml')

    param_file = LaunchConfiguration('param_file')
    odom_topic = LaunchConfiguration('odom_topic')
    frame_id = LaunchConfiguration('frame_id')
    use_sim_time = LaunchConfiguration('use_sim_time')

    ego_params = {
        'use_sim_time': use_sim_time,
        'param_file': param_file,
        'param_namespace': 'rog_map',

        # -------- FSM --------
        'fsm/flight_type': 1,                 # 1: 手动目标；2: 预设航点
        'fsm/thresh_replan_time': 1.0,
        'fsm/thresh_no_replan_meter': 2.0,
        'fsm/planning_horizon': 5.0,
        'fsm/planning_horizen_time': 3.0,
        'fsm/emergency_time': 1.0,
        'fsm/realworld_experiment': True,     # true: 不等 /traj_start_trigger
        'fsm/fail_safe': True,
        'fsm/waypoint_num': 0,

        # -------- manager --------
        'manager/max_vel': 1.5,
        'manager/max_acc': 2.5,
        'manager/max_jerk': 4.0,
        'manager/feasibility_tolerance': 0.05,
        'manager/control_points_distance': 0.4,
        'manager/planning_horizon': 5.0,
        'manager/use_distinctive_trajs': False,
        'manager/drone_id': -1,

        # -------- optimization --------
        'optimization/lambda_smooth': 1.0,
        'optimization/lambda_collision': 0.5,
        'optimization/lambda_feasibility': 0.1,
        'optimization/lambda_fitness': 1.0,
        'optimization/dist0': 0.5,
        'optimization/max_vel': 1.5,
        'optimization/max_acc': 2.5,
        'optimization/order': 3,

        # -------- bspline feasibility --------
        'bspline/limit_vel': 1.5,
        'bspline/limit_acc': 2.5,
        'bspline/limit_ratio': 1.1,
    }

    ego_planner_node = Node(
        package='ego_planner',
        executable='ego_planner_node',
        name='ego_planner_node',
        output='screen',
        parameters=[ego_params],
        remappings=[('odom_world', odom_topic)],
    )

    ego_path_publisher = Node(
        package='ego_planner',
        executable='ego_path_publisher',
        name='ego_path_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'frame_id': frame_id,
            'sample_dt': 0.1,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'param_file', default_value=default_param_file,
            description='rog_map yaml（默认 rog_map_node/config/rog_map.yaml）'),
        DeclareLaunchArgument(
            'odom_topic', default_value='/lidar_odometry',
            description='与 rog_map.yaml 的 ros_callback/odom_topic 保持一致'),
        DeclareLaunchArgument(
            'frame_id', default_value='odom',
            description='nav_msgs/Path 的坐标系'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='EGO 内部用系统时钟，建议保持 false'),
        ego_planner_node,
        ego_path_publisher,
    ])
