#!/bin/bash
# 清理 RMUC_2 相关 ROS 进程与 FastDDS 共享内存残留
# 用法: ./clean_ros.sh  [--keep-rviz]

KEEP_RVIZ=0
[ "$1" = "--keep-rviz" ] && KEEP_RVIZ=1

PATTERNS=(
  "ros2 launch"
  "robot_state_publisher"
  "joint_state_publisher"
  "ign gazebo"
  "parameter_bridge"
  "rmua19_robot_base"
  "simple_competition"
  "fast_lio"
  "small_point_lio"
  "livox_ros_driver2_node"
  "static_transform_publisher"
  "loam_interface"
  "small_gicp_relocalization"
  "sensor_scan_generation"
  "terrain_analysis"
  "fake_vel_transform"
)
[ $KEEP_RVIZ -eq 0 ] && PATTERNS+=("rviz2")

echo "=== 清理进程 ==="
for p in "${PATTERNS[@]}"; do
  if pgrep -f "$p" > /dev/null 2>&1; then
    echo "  杀掉: $p"
    pkill -9 -f "$p" 2>/dev/null
  fi
done

sleep 2

echo "=== 清理 FastDDS 共享内存 ==="
n=$(ls /dev/shm/ 2>/dev/null | grep -c "fastrtps")
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
echo "  删除 $n 个文件"

echo "=== 结果 ==="
left=$(pgrep -af "ros2 launch|robot_state_publisher|ign gazebo|parameter_bridge" 2>/dev/null | grep -v pgrep)
if [ -z "$left" ]; then
  echo "  无残留进程 ✓"
else
  echo "  仍有残留:"
  echo "$left" | sed 's/^/    /'
fi
