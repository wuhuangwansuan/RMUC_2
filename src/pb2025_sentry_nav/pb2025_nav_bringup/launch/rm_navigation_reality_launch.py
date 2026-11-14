# Copyright 2025 Lihan Chen
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.


import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node, PushRosNamespace, SetRemap
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory("pb2025_nav_bringup")
    launch_dir = os.path.join(bringup_dir, "launch")

    # Create the launch configuration variables
    namespace = LaunchConfiguration("namespace")
    slam = LaunchConfiguration("slam")
    world = LaunchConfiguration("world")
    map_yaml_file = LaunchConfiguration("map")
    prior_pcd_file = LaunchConfiguration("prior_pcd_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    autostart = LaunchConfiguration("autostart")
    use_composition = LaunchConfiguration("use_composition")
    use_respawn = LaunchConfiguration("use_respawn")
    rviz_config_file = LaunchConfiguration("rviz_config_file")
    use_robot_state_pub = LaunchConfiguration("use_robot_state_pub")
    robot_name = LaunchConfiguration("robot_name")
    use_rviz = LaunchConfiguration("use_rviz")
    origin_map_file_name = LaunchConfiguration("origin_map_file_name")

    behavior_launch_dir = os.path.join(
        get_package_share_directory("pb2025_sentry_behavior"), "launch"
    )

    # Declare the launch arguments
    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace",
        default_value="",
        description="Top-level namespace",
    )

    declare_slam_cmd = DeclareLaunchArgument(
        "slam",
        default_value="False",
        description="Whether run a SLAM. If True, it will disable small_gicp and send static tf (map->odom)",
    )

    declare_world_cmd = DeclareLaunchArgument(
        "world",
        default_value="test05",
        description="Select reality map basename, e.g. 'test05', 'testmap_01', 'testmap_02'",
    )

    declare_map_yaml_cmd = DeclareLaunchArgument(
        "map",
        default_value=os.path.join(bringup_dir, "map", "reality", "GX_test_show.yaml"),
        description="Full path to map file to load",
    )

    declare_prior_pcd_file_cmd = DeclareLaunchArgument(
        "prior_pcd_file",
        default_value=os.path.join(bringup_dir, "pcd", "reality", "GX_test_show.pcd"),
        description="Full path to prior PCD file to load",
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="False",
        description="Use simulation (Gazebo) clock if True",
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(
            bringup_dir, "config", "reality", "nav2_params.yaml"
        ),
        description="Full path to the ROS2 parameters file to use for all launched nodes",
    )

    declare_autostart_cmd = DeclareLaunchArgument(
        "autostart",
        default_value="true",
        description="Automatically startup the nav2 stack",
    )

    declare_use_composition_cmd = DeclareLaunchArgument(
        "use_composition",
        default_value="True",
        description="Whether to use composed bringup",
    )

    declare_use_respawn_cmd = DeclareLaunchArgument(
        "use_respawn",
        default_value="False",
        description="Whether to respawn if a node crashes. Applied when composition is disabled.",
    )

    declare_use_robot_state_pub_cmd = DeclareLaunchArgument(
        "use_robot_state_pub",
        default_value="True",
        description=(
            "Whether to start the robot state publisher. "
            "必须为 True，否则 base_footprint -> chassis -> gimbal_yaw 没人发布，"
            "fake_vel_transform 的 gimbal_yaw 父帧悬空，odom 到 gimbal_yaw_fake 不连通。"
            "仅当实车另有独立模块（如 standard_robot_pp_ros2）发布整棵机器人 TF 时才设 False。"
        ),
    )

    declare_robot_name_cmd = DeclareLaunchArgument(
        "robot_name",
        default_value="real_bot",
        description=("实车和仿真显式启动各自的urdf"),
    )

    declare_rviz_config_file_cmd = DeclareLaunchArgument(
        "rviz_config_file",
        default_value=os.path.join(bringup_dir, "rviz", "nav2_default_view.rviz"),
        description="Full path to the RVIZ config file to use",
    )

    declare_use_rviz_cmd = DeclareLaunchArgument(
        "use_rviz", default_value="True", description="Whether to start RVIZ"
    )

    declare_origin_map_file_name_node = DeclareLaunchArgument(
        "origin_map_file_name",default_value=os.path.join(bringup_dir, "map","origin", "origin"),
        description= "map file to help nav when slam.",
    )

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites={},
            convert_types=True,
        ),
        allow_substs=True,
    )

    # NOTE: robot_state_publisher_launch.py 内部不再自己 PushRosNamespace，
    # 这里作为顶层 include 必须自己包一层，否则带 namespace 启动时 RSP 会退到根命名空间。
    start_robot_state_publisher_cmd = GroupAction(
        condition=IfCondition(use_robot_state_pub),
        actions=[
            PushRosNamespace(namespace=namespace),
            SetRemap("/tf", "tf"),
            SetRemap("/tf_static", "tf_static"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(launch_dir, "robot_state_publisher_launch.py")
                ),
                launch_arguments={
                    "namespace": namespace,
                    "use_sim_time": use_sim_time,
                    "robot_name": robot_name,
                }.items(),
            ),
        ],
    )

    # Launch the full livox stack (driver + RVIZ + merge_cloud) via the shared launch file
    start_livox_ros_driver2_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("livox_ros_driver2"),
                "launch_ROS2",
                "rviz_MID360_launch.py",
            )
        )
    )

    # start_merge_cloud_node = Node(
    #     package="merge_cloud",
    #     executable="merge_cloud_node",
    #     name="merge_cloud_node",
    #     output="screen",
    #     namespace=namespace)

    rviz_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "rviz_launch.py")),
        condition=IfCondition(use_rviz),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            "rviz_config": rviz_config_file,
        }.items(),
    )

    bringup_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "bringup_launch.py")),
        launch_arguments={
            "namespace": namespace,
            "slam": slam,
            "map": map_yaml_file,
            "prior_pcd_file": prior_pcd_file,
            "use_sim_time": use_sim_time,
            "params_file": params_file,
            "autostart": autostart,
            "use_composition": use_composition,
            "use_respawn": use_respawn,
            "use_robot_state_pub": "False",
            "origin_map_file_name": origin_map_file_name,
        }.items(),
    )

    mapping_bootstrap_cmd = Node(
        package="pb2025_nav_bringup",
        executable="mapping_mission_manager",
        name="mapping_mission_manager",
        output="screen",
        parameters=[
            os.path.join(bringup_dir, "config", "reality", "mapping_bootstrap.yaml")
        ],
        condition=IfCondition(slam),
    )

    behavior_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(behavior_launch_dir, "pb2025_sentry_behavior_launch.py")
        ),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            "mapping_bootstrap_enabled": slam,
        }.items(),
    )
    
    # joy_teleop_cmd = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(os.path.join(launch_dir, "joy_teleop_launch.py")),
    #     launch_arguments={
    #         "namespace": namespace,
    #         "use_sim_time": use_sim_time,
    #         "joy_config_file": params_file,
    #     }.items(),
    # )

    ld = LaunchDescription()

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_slam_cmd)
    ld.add_action(declare_world_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_prior_pcd_file_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_rviz_config_file_cmd)
    ld.add_action(declare_use_robot_state_pub_cmd)
    ld.add_action(declare_robot_name_cmd)
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_origin_map_file_name_node)

    # Add the actions to launch all of the navigation nodes
    ld.add_action(start_robot_state_publisher_cmd)
    ld.add_action(start_livox_ros_driver2_node)
    ld.add_action(bringup_cmd)
    ld.add_action(mapping_bootstrap_cmd)
    # ld.add_action(behavior_cmd)
    # ld.add_action(joy_teleop_cmd)
    ld.add_action(rviz_cmd)

    return ld
