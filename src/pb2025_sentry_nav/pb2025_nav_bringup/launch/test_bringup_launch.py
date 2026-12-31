import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace, SetRemap
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory("pb2025_nav_bringup")

    # 显式指定 small_gicp 的参数文件（绝对路径）。不要用 LaunchConfiguration("params_file")，
    # 因为 robot_description27 / slam_launch 也声明了同名变量，会互相覆盖（见下方 SLAM 注释）。
    nav2_params_file = os.path.join(bringup_dir, "config", "reality", "nav2_params.yaml")

    # Create the launch configuration variables
    save_pcd = LaunchConfiguration("save_pcd")
    rviz_config_file = LaunchConfiguration("rviz_config_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_rviz = LaunchConfiguration("use_rviz")
    use_static_test_tf = LaunchConfiguration("use_static_test_tf")
    prior_pcd_file = LaunchConfiguration("prior_pcd_file")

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
        default_value=os.path.join(bringup_dir, "rviz", "nav_add_3D_planner.rviz"),
        description="Full path to the RVIZ config file to use",
    )

    declare_use_static_test_tf_cmd = DeclareLaunchArgument(
        "use_static_test_tf",
        default_value="true",
        description=(
            "Publish identity map->odom TF so that the map frame is connected "
            "for planner-only testing. Set false when localization already publishes it."
        ),
    )

    declare_prior_pcd_file_cmd = DeclareLaunchArgument(
        "prior_pcd_file",
        default_value= os.path.join(bringup_dir, "pcd", "reality", "GX_test_show.pcd"),
        description="Full path to the prior point cloud (.pcd) used for relocalization",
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

    # Node（非 ComposableNode）必须用 executable，不能用 plugin。
    # parameters 直接给 YAML 绝对路径，节点名 small_gicp_relocalization 与
    # nav2_params.yaml 中的顶层键一致，因此会读到该段参数。
    start_small_gicp_node = Node(
        package="small_gicp_relocalization",
        executable="small_gicp_relocalization_node",
        name="small_gicp_relocalization",
        output="screen",
        parameters=[nav2_params_file, {"prior_pcd_file": prior_pcd_file}],
    )

    ##//SLAM//#
    # NOTE: 必须显式传 params_file。robot_description27 的 launch 也声明了同名
    # LaunchConfiguration("params_file")（默认 params/robot_description.yaml），
    # 而 include 之间共享 launch context，robot_description 先执行后会把
    # params_file 固定成 robot_description.yaml，导致 slam_toolbox /
    # pointcloud_to_laserscan 加载不到 nav2_params.yaml（scan_topic 等全部
    # 回落为默认值 /scan）。
    start_slam_launch_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, "launch", "slam_launch.py")
        ),
        launch_arguments={
            "params_file": nav2_params_file,
        }.items(),
    )

    ##//SLAM//#


    start_rog_map_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("rog_map_node"),
                "launch",
                "rog_map.launch.py",
            )
        )
    )

    start_ego_planner_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("ego_planner"),
                         "launch",
                         "ego_planner_node.launch.py")
        )
    )

    ##//test node//#
    static_map_to_odom_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_map_to_odom_tf",
        output="screen",
        condition=IfCondition(use_static_test_tf),
        arguments=["0", "0", "0", "0", "0", "0", "map", "odom"],
    )

    ld = LaunchDescription()

    # Declare the launch options
    ld.add_action(declare_save_pcd_cmd)
    ld.add_action(declare_rviz_config_file_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(declare_use_static_test_tf_cmd)
    ld.add_action(declare_prior_pcd_file_cmd)


    # Add the actions to launch all of the navigation nodes
    ld.add_action(start_livox_ros_driver2_node)
    ld.add_action(start_robot_description27)
    ld.add_action(start_small_point_lio_node)
    ld.add_action(start_loam_interface_node)
    # ld.add_action(start_small_gicp_node)
    ##//SLAM//#
    # ld.add_action(start_slam_launch_node)
    ##//SLAM//#
    # ld.add_action(start_rog_map_node)
    ld.add_action(start_ego_planner_node)

    ##//test node//#
    # ld.add_action(static_map_to_odom_tf)
    ##//test node//#

    ld.add_action(rviz_cmd)

    return ld

