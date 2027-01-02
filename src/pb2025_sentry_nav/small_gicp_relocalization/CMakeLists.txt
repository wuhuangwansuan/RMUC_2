cmake_minimum_required(VERSION 3.11)
project(small_gicp_relocalization)

## Use C++14
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
# add_definitions(-Wall -Werror)

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

#######################
## Find dependencies ##
#######################

find_package(ament_cmake_auto REQUIRED)
find_package(OpenMP REQUIRED)
find_package(Threads REQUIRED)
find_package(small_gicp QUIET)
ament_auto_find_build_dependencies()

if(NOT small_gicp_FOUND)
  # 未找到系统安装的 small_gicp 时，使用随包自带的源码（third_party/small_gicp）构建，
  # 不再联网 clone GitHub 仓库，远端仓库克隆后离线即可编译
  message(STATUS
    "System-installed small_gicp not found. Building vendored small_gicp from third_party/small_gicp..."
  )

  if(NOT TARGET Eigen3::Eigen)
    find_package(Eigen3 QUIET CONFIG)
  endif()
  if(NOT TARGET Eigen3::Eigen)
    message(FATAL_ERROR "Eigen3 not found. Install libeigen3-dev (provides Eigen3::Eigen).")
  endif()

  set(SMALL_GICP_VENDOR_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/small_gicp")
  add_library(small_gicp STATIC
    ${SMALL_GICP_VENDOR_DIR}/src/small_gicp/registration/registration.cpp
    ${SMALL_GICP_VENDOR_DIR}/src/small_gicp/registration/registration_helper.cpp
  )
  set_target_properties(small_gicp PROPERTIES POSITION_INDEPENDENT_CODE ON)
  target_include_directories(small_gicp PUBLIC
    $<BUILD_INTERFACE:${SMALL_GICP_VENDOR_DIR}/include>
  )
  target_compile_features(small_gicp PUBLIC cxx_std_17)
  target_link_libraries(small_gicp PUBLIC
    Eigen3::Eigen
    OpenMP::OpenMP_CXX
  )
  # ===== [RELOC-FIX] 区分内置构建与 find_package 两种来源的 target 名 =====
  set(SMALL_GICP_TARGET small_gicp)
else()
  # find_package 导出的目标带命名空间
  set(SMALL_GICP_TARGET small_gicp::small_gicp)
endif()

###########
## Build ##
###########

ament_auto_add_library(${PROJECT_NAME} SHARED
  DIRECTORY src
)

target_link_libraries(${PROJECT_NAME}
  OpenMP::OpenMP_CXX
  Threads::Threads
  ${SMALL_GICP_TARGET}   # [RELOC-FIX] 兼容两种 target 名
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN small_gicp_relocalization::SmallGicpRelocalizationNode
  EXECUTABLE ${PROJECT_NAME}_node
)

#############
## Testing ##
#############

if(BUILD_TESTING)
  set(ament_cmake_clang_format_CONFIG_FILE "${CMAKE_SOURCE_DIR}/.clang-format")
  set(ament_cmake_clang_tidy_CONFIG_FILE "${CMAKE_SOURCE_DIR}/.clang-tidy")
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

#############
## Install ##
#############

ament_auto_package(
  INSTALL_TO_SHARE
  launch
)
