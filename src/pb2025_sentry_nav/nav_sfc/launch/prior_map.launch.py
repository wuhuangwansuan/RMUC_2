from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('enabled', default_value='true',
                              description='是否加载先验地图'),
        DeclareLaunchArgument('yaml_path', default_value='/home/whws/code/RMUC_2/src/pb2025_sentry_nav/pb2025_nav_bringup/map/RMUC26.yaml',
                              description='nav2 地图 yaml 路径'),
        DeclareLaunchArgument('frame_id', default_value='map',
                              description='覆盖先验地图坐标系，空串表示不覆盖'),
        DeclareLaunchArgument('topic_name', default_value='map',
                              description='输出地图话题'),
        Node(
            package='nav_sfc',
            executable='prior_map_node',
            name='prior_map_node',
            output='screen',
            parameters=[{
                'enabled': ParameterValue(LaunchConfiguration('enabled'), value_type=bool),
                'yaml_path': LaunchConfiguration('yaml_path'),
                'frame_id': LaunchConfiguration('frame_id'),
                'topic_name': LaunchConfiguration('topic_name'),
            }],
        ),
    ])

