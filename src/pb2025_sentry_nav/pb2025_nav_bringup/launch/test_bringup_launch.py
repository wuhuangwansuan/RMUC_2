import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace, SetRemap
from launch_ros.descriptions import ParameterFile
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory("pb2025_nav_bringup")

    # Create the launch configuration variables
    save_pcd = LaunchConfiguration("save_pcd")
    rviz_config_file = LaunchConfiguration("rviz_config_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_rviz = LaunchConfiguration("use_rviz")

    declare_save_pcd_cmd = DeclareLaunchArgument(
        "save_pcd",
        default_value="false",
        description="whether use save pcd or not",
    )

    declare_use_rviz_cmd = DeclareLaunchArgument(
        "use_rviz",
        default_value="true",
        description="Whether to start RVIZ",
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Whether to use simulation time",
    )

    declare_rviz_config_file_cmd = DeclareLaunchArgument(
        "rviz_config_file",
        default_value=os.path.join(bringup_dir, "rviz", "nav2_default_view.rviz"),
        description="Full path to the RVIZ config file to use",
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

    rviz_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_dir, "launch", "rviz_launch.py")),
        condition=IfCondition(use_rviz),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "rviz_config": rviz_config_file,
        }.items(),
    )

    start_small_point_lio_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("small_point_lio"),
                "launch",
                "small_point_lio.launch.py"
            )
        )

    )

    start_robot_description27 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("robot_description27"),
                "launch",
                "robot_description_launch.py"
            )
        )

    )

    start_loam_interface_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("loam_interface"),
                "launch",
                "loam_interface_launch.py"
            )
        )
    )

    start_rog_map_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("rog_map"),
                "launch",
                "rog_map.launch.py",
            )
        )
    )

    ld = LaunchDescription()

    # Declare the launch options
    ld.add_action(declare_save_pcd_cmd)


    # Add the actions to launch all of the navigation nodes
    ld.add_action(start_livox_ros_driver2_node)
    ld.add_action(start_robot_description27)
    ld.add_action(start_small_point_lio_node)
    ld.add_action(start_loam_interface_node)
    ld.add_action(start_rog_map_node)

    return ld
