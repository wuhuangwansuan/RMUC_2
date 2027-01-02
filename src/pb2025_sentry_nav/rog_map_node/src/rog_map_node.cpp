/**
* This file is part of ROG-Map (ROS2 port)
*
* 独立的 rog_map 节点：读取 yaml 参数、构造 ROGMap、起多线程 executor。
*/

#include <rclcpp/rclcpp.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <pcl/console/print.h>

#include <rog_map/rog_map.h>

#include <memory>
#include <string>

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
  
    pcl::console::setVerbosityLevel(pcl::console::L_ALWAYS);

    auto node = std::make_shared<rclcpp::Node>("rog_map_node");

    std::string param_file = node->declare_parameter<std::string>("param_file", "");
    const std::string param_ns = node->declare_parameter<std::string>("param_namespace", "rog_map");

    if (param_file.empty()) {
        try {
            param_file = ament_index_cpp::get_package_share_directory("rog_map_node") + "/config/rog_map.yaml";
        } catch (const std::exception &e) {
            RCLCPP_ERROR(node->get_logger(), "Failed to locate rog_map_node share dir: %s", e.what());
            rclcpp::shutdown();
            return 1;
        }
    }

    RCLCPP_INFO(node->get_logger(), "ROG-Map param file: %s (namespace: %s)",
                param_file.c_str(), param_ns.c_str());

    rog_map::Config cfg(param_file, param_ns);

    if (!cfg.ros_callback_en) {
        RCLCPP_WARN(node->get_logger(),
                    "ros_callback/enable is false: the node will build nothing. "
                    "Set it to true in the yaml, or drive ROGMap::updateMap() yourself.");
    }

    // node 必须先于 rog_map_ptr 构造、后于其析构
    auto rog_map_ptr = std::make_shared<rog_map::ROGMap>(node.get(), cfg);

    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_node(node);
    executor.spin();

    rog_map_ptr.reset();
    rclcpp::shutdown();
    return 0;
}
