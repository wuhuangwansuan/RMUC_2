cmake_minimum_required(VERSION 3.16)
project(rog_map_node)

# ---------------------------------------------------------------------------
# ROS2 (ament_cmake) 版本
# 相对上游 catkin 版本移除：dynamic_reconfigure / message_generation /
# message_filters / pcl_ros / rosfmt，libdw 也不再需要（backward.hpp 未被引用）
# ---------------------------------------------------------------------------

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# 局部地图原点放在体素角上（与上游默认一致）
add_definitions(-DORIGIN_AT_CORNER)
# 仅供 DEBUG_FILE_DIR 的默认日志目录使用，可在 yaml 中用 log_dir 覆盖
add_definitions(-DROOT_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/\")

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(ament_index_cpp REQUIRED)

find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters)
find_package(yaml-cpp REQUIRED)

if(TARGET yaml-cpp::yaml-cpp)
  set(YAML_CPP_TARGET yaml-cpp::yaml-cpp)
else()
  set(YAML_CPP_TARGET yaml-cpp)
endif()

file(GLOB ROG_LIB_SRCS CONFIGURE_DEPENDS
  ${CMAKE_CURRENT_SOURCE_DIR}/src/rog_map/*.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/include/utils/*.cpp)

# 库目标改名，避免与新的 rog_map 库包导出同名 librog_map.a
add_library(rog_map_node_core STATIC ${ROG_LIB_SRCS})

target_include_directories(rog_map_node_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

target_include_directories(rog_map_node_core SYSTEM PUBLIC
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS})

# ROS2 包统一用 ament_target_dependencies 处理 include/lib（Humble 的 pcl_conversions
# 没有导出 IMPORTED target，只能走这条路）
ament_target_dependencies(rog_map_node_core
  rclcpp
  std_msgs
  builtin_interfaces
  geometry_msgs
  nav_msgs
  sensor_msgs
  visualization_msgs
  pcl_conversions
  tf2_ros)

# 注意：ament_target_dependencies 用的是 plain 签名，这里不能再用 PUBLIC/PRIVATE 关键字
target_link_libraries(rog_map_node_core
  ${YAML_CPP_TARGET}
  ${PCL_LIBRARIES})

# ---------------------------------------------------------------------------
# 可执行节点
# ---------------------------------------------------------------------------
add_executable(rog_map_node src/rog_map_node.cpp)
target_link_libraries(rog_map_node PRIVATE rog_map_node_core ament_index_cpp::ament_index_cpp)

# ---------------------------------------------------------------------------
# 安装
# ---------------------------------------------------------------------------
install(TARGETS rog_map_node_core rog_map_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_libraries(rog_map_node_core)
ament_export_dependencies(rclcpp std_msgs sensor_msgs nav_msgs visualization_msgs tf2_ros pcl_conversions)
ament_package()