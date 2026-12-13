#ifndef NAV_SFC__FAST_PLANNER__FAST_PLANNER_2D_HPP_
#define NAV_SFC__FAST_PLANNER__FAST_PLANNER_2D_HPP_

#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "fast_planner/theta_star.hpp"

namespace nav_sfc
{

/**
 * @brief Theta* 全局规划节点
 *
 * 输入：
 *   prior_map_topic  先验 OccupancyGrid（transient_local）
 *   goal_topic       RViz 2D Goal Pose
 * 输出：
 *   path_topic       全局路径 nav_msgs::Path
 *   inflated_map     膨胀后的调试地图
 *
 * 规划坐标系取先验地图的 header.frame_id；机器人位置从
 * map_frame -> base_frame 的 TF 获取。
 */
class FastPlanner2DNode : public rclcpp::Node
{
public:
  FastPlanner2DNode();

private:
  using OccupancyGrid = nav_msgs::msg::OccupancyGrid;

  void onPriorMap(const OccupancyGrid::ConstSharedPtr & msg);                   // 收到先验地图
  void onGoal(const geometry_msgs::msg::PoseStamped::ConstSharedPtr & msg);     // 收到目标点
  void planToGoal();                                                            // 执行一次全局规划
  bool lookupRobotPose(Eigen::Vector2d & start);                                // TF 查询机器人位置
  void publishPath(const std::vector<Eigen::Vector2d> & path);                  // 发布全局路径
  void publishInflatedMap();                                                    // 发布膨胀调试地图

  nav_msgs::msg::OccupancyGrid prior_map_;
  std::string map_frame_;       // 先验地图所在坐标系（规划坐标系）
  std::string odom_frame_;      // 里程计坐标系（当前用于地图无 frame 时的兜底）
  std::string base_frame_;      // 机器人本体坐标系
  std::string prior_map_topic_;

  double inflation_radius_{0.20};
  ThetaStar planner_;

  bool has_map_{false};
  bool has_goal_{false};
  geometry_msgs::msg::PoseStamped goal_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr prior_map_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr inflated_map_pub_;
  rclcpp::TimerBase::SharedPtr replan_timer_;
};

}  // namespace nav_sfc

#endif  // NAV_SFC__FAST_PLANNER__FAST_PLANNER_2D_HPP_
