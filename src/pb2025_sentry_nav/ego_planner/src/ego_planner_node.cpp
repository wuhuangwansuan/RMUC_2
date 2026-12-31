#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <pcl/console/print.h>
#include <iostream>

#include <rog_map/rog_map.h>

#include <ego_planner/ego_replan_fsm.h>

using namespace ego_planner;

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);

  // rog_map 用 pcl::PointXYZINormal 接收点云；输入的 PointXYZI 没有
  // normal_x/normal_y/normal_z/curvature 字段，pcl::fromROSMsg 每帧都会
  // 打 WARN。这些字段 rog_map 并不使用，直接压低 PCL 日志等级。
  pcl::console::setVerbosityLevel(pcl::console::L_ALWAYS);

  auto node = std::make_shared<rclcpp::Node>("ego_planner_node");

  // rog_map 参数文件：默认用 rog_map_node 包内的 config/rog_map.yaml
  const std::string param_file = node->declare_parameter<std::string>(
      "param_file",
      ament_index_cpp::get_package_share_directory("rog_map_node") + "/config/rog_map.yaml");
  const std::string param_ns =
      node->declare_parameter<std::string>("param_namespace", "rog_map");

  RCLCPP_INFO(node->get_logger(), "ROG-Map param file: %s (namespace: %s)",
              param_file.c_str(), param_ns.c_str());

  // 进程内建图：ROGMap 自带点云/里程计订阅与滑动地图
  rog_map::Config cfg(param_file, param_ns);
  auto rog_map_ptr = std::make_shared<rog_map::ROGMap>(node.get(), cfg);

  EGOReplanFSM rebo_replan;
  rebo_replan.init(node, std::static_pointer_cast<rog_map::ProbMap>(rog_map_ptr));

  // ROGMap 建图定时器与 FSM 定时器需要并行执行
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  executor.spin();

  rog_map_ptr.reset();
  rclcpp::shutdown();

  return 0;
}

// #include <ros/ros.h>
// #include <csignal>
// #include <visualization_msgs/Marker.h>

// #include <plan_manage/ego_replan_fsm.h>

// using namespace ego_planner;

// void SignalHandler(int signal) {
//   if(ros::isInitialized() && ros::isStarted() && ros::ok() && !ros::isShuttingDown()){
//     ros::shutdown();
//   }
// }

// int main(int argc, char **argv) {

//   signal(SIGINT, SignalHandler);
//   signal(SIGTERM,SignalHandler);

//   ros::init(argc, argv, "ego_planner_node", ros::init_options::NoSigintHandler);
//   ros::NodeHandle nh("~");

//   EGOReplanFSM rebo_replan;

//   rebo_replan.init(nh);

//   // ros::Duration(1.0).sleep();
//   ros::AsyncSpinner async_spinner(4);
//   async_spinner.start();
//   ros::waitForShutdown();

//   return 0;
// }