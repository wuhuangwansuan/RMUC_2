cmake_minimum_required(VERSION 3.16)
project(nav_sfc)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(nav2_map_server REQUIRED)
find_package(Eigen3 REQUIRED)

# ---------------------------------------------------------------------------
# Theta* 规划库：OccupancyGrid + 距离场 -> 路径
# ---------------------------------------------------------------------------
add_library(nav_sfc_theta_star STATIC
  src/fast_planner/theta_star.cpp
)

target_include_directories(nav_sfc_theta_star PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

target_include_directories(nav_sfc_theta_star SYSTEM PUBLIC
  ${EIGEN3_INCLUDE_DIR})

ament_target_dependencies(nav_sfc_theta_star
  nav_msgs
)

# ---------------------------------------------------------------------------
# 先验地图节点：加载 nav2 地图 yaml，计算距离场并发布 OccupancyGrid
# ---------------------------------------------------------------------------
add_executable(prior_map_node
  src/fast_planner/prior_map_node.cpp
)

target_include_directories(prior_map_node SYSTEM PRIVATE
  ${EIGEN3_INCLUDE_DIR})

ament_target_dependencies(prior_map_node
  rclcpp
  nav_msgs
  nav2_map_server
)

# ---------------------------------------------------------------------------
# Theta* 全局规划节点
# ---------------------------------------------------------------------------
add_executable(fast_planner_2d
  src/fast_planner/fast_planner_2d.cpp
)

target_include_directories(fast_planner_2d SYSTEM PRIVATE
  ${EIGEN3_INCLUDE_DIR})

ament_target_dependencies(fast_planner_2d
  rclcpp
  nav_msgs
  geometry_msgs
  tf2_ros
  tf2_geometry_msgs
)

target_link_libraries(fast_planner_2d nav_sfc_theta_star)

# ---------------------------------------------------------------------------
# 安装
# ---------------------------------------------------------------------------
install(TARGETS nav_sfc_theta_star prior_map_node fast_planner_2d
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_libraries(nav_sfc_theta_star)
ament_export_dependencies(nav_msgs Eigen3)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
