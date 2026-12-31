#include "fast_planner/fast_planner_2d.hpp"

#include <chrono>
#include <cmath>
#include <utility>

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace nav_sfc
{

FastPlanner2DNode::FastPlanner2DNode()
: Node("fast_planner_2d")
{
  odom_frame_ = declare_parameter("odom_frame", std::string("odom"));
  base_frame_ = declare_parameter("base_frame", std::string("base_footprint"));
  prior_map_topic_ = declare_parameter("prior_map_topic", std::string("map"));
  const std::string goal_topic = declare_parameter("goal_topic", std::string("goal_pose"));
  const std::string path_topic = declare_parameter("path_topic", std::string("plan"));
  const double replan_period = declare_parameter("replan_period", 1.0);

  inflation_radius_ = declare_parameter("inflation_radius", 0.20);

  // ThetaStarOptions 只是把几个参数打包传给 Theta*，只在这里临时使用
  ThetaStarOptions options;
  options.allow_unknown = declare_parameter("allow_unknown", false);
  options.inflation_radius = inflation_radius_;
  options.w_euclidean = declare_parameter("w_euclidean", 1.0);
  options.w_heuristic = declare_parameter("w_heuristic", 1.0);
  options.w_clearance = declare_parameter("w_clearance", 0.0);
  options.preferred_clearance = declare_parameter("preferred_clearance", 0.35);
  planner_.setOptions(options);

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  path_pub_ = create_publisher<nav_msgs::msg::Path>(path_topic, 1);
  inflated_map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
    "inflated_map", rclcpp::QoS(1).transient_local().reliable());

  prior_map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
    prior_map_topic_, rclcpp::QoS(1).transient_local().reliable(),
    [this](const nav_msgs::msg::OccupancyGrid::ConstSharedPtr & msg) {onPriorMap(msg);});

  goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
    goal_topic, 10,
    [this](const geometry_msgs::msg::PoseStamped::ConstSharedPtr & msg) {onGoal(msg);});

  if (replan_period > 0.0) {
    replan_timer_ = create_wall_timer(
      std::chrono::duration<double>(replan_period), [this]() {planToGoal();});
  }

  RCLCPP_INFO(
    get_logger(), "fast_planner_2d ready: inflation %.2f m, replan %.1f s",
    inflation_radius_, replan_period);
}

void FastPlanner2DNode::onPriorMap(const OccupancyGrid::ConstSharedPtr & msg)
{
  if (!planner_.setMap(*msg)) {
    RCLCPP_ERROR(get_logger(), "prior map is invalid");
    return;
  }

  prior_map_ = *msg;
  map_frame_ = msg->header.frame_id.empty() ? odom_frame_ : msg->header.frame_id;
  has_map_ = true;

  publishInflatedMap();
  RCLCPP_INFO(
    get_logger(), "prior map ready: %u x %u @ %.3f m, planning frame '%s'",
    msg->info.width, msg->info.height, msg->info.resolution, map_frame_.c_str());

  planToGoal();
}

void FastPlanner2DNode::onGoal(const geometry_msgs::msg::PoseStamped::ConstSharedPtr & msg)
{
  goal_ = *msg;
  has_goal_ = true;
  planToGoal();
}

void FastPlanner2DNode::planToGoal()
{
  if (!has_map_ || !has_goal_) {
    return;
  }

  Eigen::Vector2d start;
  if (!lookupRobotPose(start)) {
    return;
  }

  geometry_msgs::msg::PoseStamped goal = goal_;
  if (goal.header.frame_id != map_frame_) {
    try {
      goal = tf_buffer_->transform(goal, map_frame_);
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "cannot transform goal to '%s': %s", map_frame_.c_str(), e.what());
      return;
    }
  }

  std::vector<Eigen::Vector2d> path;
  if (!planner_.plan(
      start, Eigen::Vector2d(goal.pose.position.x, goal.pose.position.y), path))
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Theta* failed: (%.2f, %.2f) -> (%.2f, %.2f), opened %d nodes",
      start.x(), start.y(), goal.pose.position.x, goal.pose.position.y,
      planner_.nodesOpened());
    return;
  }

  publishPath(path);
}

bool FastPlanner2DNode::lookupRobotPose(Eigen::Vector2d & start)
{
  try {
    const auto tf = tf_buffer_->lookupTransform(
      map_frame_, base_frame_, tf2::TimePointZero);
    start = Eigen::Vector2d(tf.transform.translation.x, tf.transform.translation.y);
    return true;
  } catch (const tf2::TransformException & e) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "TF %s -> %s failed: %s", map_frame_.c_str(), base_frame_.c_str(), e.what());
    return false;
  }
}

void FastPlanner2DNode::publishPath(const std::vector<Eigen::Vector2d> & path)
{
  nav_msgs::msg::Path msg;
  msg.header.frame_id = map_frame_;
  msg.header.stamp = now();
  msg.poses.reserve(path.size());

  for (size_t i = 0; i < path.size(); ++i) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = msg.header;
    pose.pose.position.x = path[i].x();
    pose.pose.position.y = path[i].y();

    double yaw = 0.0;
    if (i + 1 < path.size()) {
      yaw = std::atan2(path[i + 1].y() - path[i].y(), path[i + 1].x() - path[i].x());
    } else if (i > 0) {
      yaw = std::atan2(path[i].y() - path[i - 1].y(), path[i].x() - path[i - 1].x());
    }
    pose.pose.orientation.z = std::sin(0.5 * yaw);
    pose.pose.orientation.w = std::cos(0.5 * yaw);

    msg.poses.push_back(pose);
  }

  path_pub_->publish(msg);
  RCLCPP_INFO(get_logger(), "global plan published: %zu poses", msg.poses.size());
}

void FastPlanner2DNode::publishInflatedMap()
{
  auto msg = prior_map_;
  const auto & distance = planner_.distanceField();

  for (size_t i = 0; i < msg.data.size() && i < distance.size(); ++i) {
    if (msg.data[i] > 0) {
      msg.data[i] = 100;                  // 原始障碍
    } else if (msg.data[i] == 0 && distance[i] <= inflation_radius_) {
      msg.data[i] = 50;                   // 膨胀层
    }
  }

  msg.header.stamp = now();
  inflated_map_pub_->publish(msg);
}

}  // namespace nav_sfc

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<nav_sfc::FastPlanner2DNode>());
  rclcpp::shutdown();
  return 0;
}
