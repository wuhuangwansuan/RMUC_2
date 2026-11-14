import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import launch

################### user configure parameters for ros2 start ###################
xfer_format   = 1    # 0-Pointcloud2(PointXYZRTL), 1-customized pointcloud format
multi_topic   = 1    # 0-All LiDARs share the same topic, 1-One LiDAR one topic
data_src      = 0    # 0-lidar, others-Invalid data src
publish_freq  = 20.0 # freqency of publish, 5.0, 10.0, 20.0, 50.0, etc.
output_type   = 0
frame_id      = 'right_lidar' # frame_id in published point cloud message, e.g., right_lidar, left_lidar, etc.
lvx_file_path = '/home/livox/livox_test.lvx'
cmdline_bd_code = 'livox0000000001'

cur_path = os.path.split(os.path.realpath(__file__))[0] + '/'
cur_config_path = cur_path + '../config'
rviz_config_path = os.path.join(cur_config_path, 'display_point_cloud_ROS2.rviz')
user_config_path = os.path.join(cur_config_path, 'MID360_config.json')
################### user configure parameters for ros2 end #####################

livox_ros2_params = [
    {"xfer_format": xfer_format},
    {"multi_topic": multi_topic},
    {"data_src": data_src},
    {"publish_freq": publish_freq},
    {"output_data_type": output_type},
    {"frame_id": frame_id},
    {"lvx_file_path": lvx_file_path},
    {"user_config_path": user_config_path},
    {"cmdline_input_bd_code": cmdline_bd_code}
]


def generate_launch_description():
    livox_driver = Node(
        package='livox_ros_driver2',
        executable='livox_ros_driver2_node',
        name='livox_lidar_publisher',
        output='screen',
        parameters=livox_ros2_params
        )

    livox_rviz = Node(
            package='rviz2',
            executable='rviz2',
            output='screen',
            arguments=['--display-config', rviz_config_path]
        )

    # 注意: base_footprint -> right_lidar / left_lidar 两条外参不再在这里发布。
    # 它已统一由 pb2025_robot_description 的 URDF 经 robot_state_publisher 提供：
    # 实车见 `real_bot.sdf.xmacro` 的 right_lidar/left_lidar joint，
    # 仿真见 `simulation_robot.sdf.xmacro` 的 livox_link。
    # 若在这里再发一次，同一个父子帧会有两个发布者，tf_static 后到者覆盖，
    # 只改一边（例如重新标定只改这里）就会导致 TF 来回跳变。
    #
    # 外参标定记录（改实车外参请改 `real_bot.sdf.xmacro` 里对应 joint pose）：
    #   left_lidar 由 right_lidar 关于 base_footprint 的 y = 0 平面精确镜像得到：
    #     (x, -y, z)，两个安装位 y = -/+178.97 mm，间距 357.94 mm；
    #     姿态镜像 rpy -> (-roll, pitch, -yaw)，再叠加两项实测修正：
    #       +3.500 度 yaw —— 真实装配的相对偏航误差；
    #       绕 base x 轴 -1.000 度 —— 159 点云在 +y (左) 侧翘起。
    #     若过冲，先改回 -0.500 度：roll -0.644959, pitch 0.947872, yaw 1.058817。
    #     两项修正只改姿态，位置必须保持不动。
    #   right_lidar 位置来自机械图纸：x = -148.20 mm, y = -178.97 mm,
    #     z = 432.51 mm（离地高度，量至雷达光学中心）；
    #     roll / pitch 由 GX_test_show.pcd 的地面平面标定：该点云在 right_lidar 系下
    #     地面法向 n = [-0.807707, 0.351012, 0.473709]，解 R @ n = e_z 可精确摆平
    #     （残差 0.00003 度）；yaw 为假设值（地平面无法约束绕竖直轴旋转）。
    #
    # 双雷达装配体整体修正：绕 base_footprint +x 轴滚转 -1.000 度后，
    #   实车外参更新为：
    #     right_lidar: xyz = (-0.14820, -0.17139, 0.43557),
    #                  rpy = (0.622117, 0.925473, -1.016125)
    #     left_lidar:  xyz = (-0.14820,  0.18649, 0.42932),
    #                  rpy = (-0.667666, 0.970576, 1.040224)

    # FAST-LIO extrinsic is defined as T_imu_lidar, so publish the inverse here:
    # right_lidar -> imu_link
    # 这一条保留：imu_link 是 FAST-LIO 的 sensor_frame_id，不是物理 link，
    # URDF 里没有对应关节，只能由这里补。
    right_lidar_to_imu_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='right_lidar_to_imu_broadcaster',
        arguments=[
            '--x', '0.011', '--y', '0.02329', '--z', '-0.04412',
            '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
            '--frame-id', 'right_lidar', '--child-frame-id', 'imu_link'
        ]
    )

    return LaunchDescription([
        livox_driver,
        #livox_rviz,
        right_lidar_to_imu_tf,
    ])
