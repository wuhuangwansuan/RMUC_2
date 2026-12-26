import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


OVERRIDES = {
    'device_name': str, 'baud_rate': int, 'flow_control': str, 'parity': str,
    'stop_bits': str, 'dry_run': bool, 'debug_raw_hex': bool,
    'require_motion_enable': bool, 'velocity_timeout_sec': float, 'enable_timeout_sec': float,
}


def launch_driver(context):
    overrides = {
        name: ParameterValue(LaunchConfiguration(name), value_type=kind)
        for name, kind in OVERRIDES.items() if LaunchConfiguration(name).perform(context)
    }
    return [Node(
        package='rm_serial_driver', executable='rm_serial_driver_node',
        namespace=LaunchConfiguration('namespace'), output='screen',
        parameters=[LaunchConfiguration('config_file'), overrides],
    )]


def generate_launch_description():
    config = os.path.join(get_package_share_directory('rm_serial_driver'),
                          'config', 'serial_driver.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=config),
        DeclareLaunchArgument('namespace', default_value=''),
        *[DeclareLaunchArgument(key, default_value='') for key in OVERRIDES],
        OpaqueFunction(function=launch_driver),
    ])
