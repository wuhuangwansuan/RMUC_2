// ============================================================================
// 把 EGO-planner 的 B 样条轨迹采样成 nav_msgs::Path 发布
//
// 订阅：planning/bspline   (traj_utils/msg/Bspline，EGO FSM 每次重规划都会发)
// 发布：planning/path      (nav_msgs/msg/Path，frame_id 参数默认 odom)
//
// 注意：EGO 的 B 样条是滚动时域的局部最优轨迹，每次重规划都会覆盖；
//      本节点每次收到新 Bspline 就重新采样并发布一条完整 Path。
// ============================================================================

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include <Eigen/Eigen>
#include <rclcpp/rclcpp.hpp>

#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <bspline_opt/uniform_bspline.h>
#include <traj_utils/msg/bspline.hpp>

using ego_planner::UniformBspline;

class EgoPathPublisher : public rclcpp::Node
{
public:
  EgoPathPublisher() : rclcpp::Node("ego_path_publisher")
  {
    frame_id_ = declare_parameter<std::string>("frame_id", "odom");
    sample_dt_ = declare_parameter<double>("sample_dt", 0.1);
    if (sample_dt_ <= 1e-3)
    {
      RCLCPP_WARN(get_logger(), "sample_dt=%.4f is too small, fallback to 0.1 s", sample_dt_);
      sample_dt_ = 0.1;
    }

    // transient_local：RViz 晚加入也能拿到最后一条路径
    rclcpp::QoS qos(1);
    qos.transient_local();
    path_pub_ = create_publisher<nav_msgs::msg::Path>("planning/path", qos);

    bspline_sub_ = create_subscription<traj_utils::msg::Bspline>(
        "planning/bspline", 10,
        [this](const traj_utils::msg::Bspline::SharedPtr msg) { bsplineCallback(msg); });

    RCLCPP_INFO(get_logger(), "ego_path_publisher ready: frame_id=%s, sample_dt=%.3f s",
                frame_id_.c_str(), sample_dt_);
  }

private:
  void bsplineCallback(const traj_utils::msg::Bspline::SharedPtr msg)
  {
    if (!msg || msg->pos_pts.size() < 2 || msg->knots.size() < 2)
    {
      RCLCPP_WARN(get_logger(), "empty Bspline received, skip");
      return;
    }

    Eigen::MatrixXd pos_pts(3, static_cast<int>(msg->pos_pts.size()));
    for (size_t i = 0; i < msg->pos_pts.size(); ++i)
    {
      pos_pts(0, static_cast<int>(i)) = msg->pos_pts[i].x;
      pos_pts(1, static_cast<int>(i)) = msg->pos_pts[i].y;
      pos_pts(2, static_cast<int>(i)) = msg->pos_pts[i].z;
    }

    Eigen::VectorXd knots(static_cast<int>(msg->knots.size()));
    for (size_t i = 0; i < msg->knots.size(); ++i)
    {
      knots(static_cast<int>(i)) = msg->knots[i];
    }

    UniformBspline pos_traj(pos_pts, msg->order, 0.1);
    pos_traj.setKnot(knots);

    const double duration = pos_traj.getTimeSum();
    if (!std::isfinite(duration) || duration <= 0.0)
    {
      RCLCPP_WARN(get_logger(), "invalid Bspline duration=%.3f s, skip", duration);
      return;
    }

    nav_msgs::msg::Path path;
    path.header.stamp = now();
    path.header.frame_id = frame_id_;

    const int samples = static_cast<int>(std::floor(duration / sample_dt_)) + 1;
    path.poses.reserve(static_cast<size_t>(samples) + 1);

    for (double t = 0.0; t <= duration + 1e-9; t += sample_dt_)
    {
      const Eigen::Vector3d p = pos_traj.evaluateDeBoorT(std::min(t, duration));
      geometry_msgs::msg::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position.x = p.x();
      pose.pose.position.y = p.y();
      pose.pose.position.z = p.z();
      pose.pose.orientation.w = 1.0;
      path.poses.push_back(pose);
    }

    // 补一个精确终点（采样步长通常除不尽）
    const Eigen::Vector3d p_end = pos_traj.evaluateDeBoorT(duration);
    geometry_msgs::msg::PoseStamped pose_end;
    pose_end.header = path.header;
    pose_end.pose.position.x = p_end.x();
    pose_end.pose.position.y = p_end.y();
    pose_end.pose.position.z = p_end.z();
    pose_end.pose.orientation.w = 1.0;
    if (path.poses.empty() ||
        std::hypot(path.poses.back().pose.position.x - p_end.x(),
                   path.poses.back().pose.position.y - p_end.y()) > 1e-3)
    {
      path.poses.push_back(pose_end);
    }

    path_pub_->publish(path);

    RCLCPP_INFO(get_logger(), "published 3D path: %zu poses, duration=%.2f s, traj_id=%u",
                path.poses.size(), duration, msg->traj_id);
  }

  std::string frame_id_;
  double sample_dt_{0.1};
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Subscription<traj_utils::msg::Bspline>::SharedPtr bspline_sub_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<EgoPathPublisher>());
  rclcpp::shutdown();
  return 0;
}
