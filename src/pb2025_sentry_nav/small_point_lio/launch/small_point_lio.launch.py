from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import PathJoinSubstitution,LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    save_pcd = LaunchConfiguration("save_pcd")

    declare_save_pcd_cmd = DeclareLaunchArgument(
        "save_pcd",
        default_value="false",
        description="only save pcd when start slam"
    )

    small_point_lio_node = Node(
        package="small_point_lio",
        executable="small_point_lio_node",
        name="small_point_lio",
        output="screen",
        parameters=[
            {"save_pcd":save_pcd},
            PathJoinSubstitution(
                [
                    FindPackageShare("small_point_lio"),
                    "config",
                    "mid360.yaml",
                ]
            )
        ],
    )

    ld = LaunchDescription()
    ld.add_action(declare_save_pcd_cmd)
    ld.add_action(small_point_lio_node)
    return ld