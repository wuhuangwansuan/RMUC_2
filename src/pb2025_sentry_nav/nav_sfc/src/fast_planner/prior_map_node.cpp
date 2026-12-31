#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <nav2_map_server/map_io.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>

namespace nav_sfc
{

/**
 * @brief 先验平面地图托管节点（仿 nav2 map_server：加载 yaml + pgm/png，发布 OccupancyGrid）
 *
 * 启动：
 *   ros2 launch nav_sfc prior_map.launch.py enabled:=true \
 *       yaml_path:=/path/to/map.yaml
 * 或：
 *   ros2 run nav_sfc prior_map_node --ros-args -p enabled:=true \
 *       -p yaml_path:=/path/to/map.yaml
 *
 * 输出（与 nav2 map_server 相同的 transient_local QoS，RViz/规划器晚上线也能收到）：
 *   map   nav_msgs/OccupancyGrid
 */
class PriorMapNode : public rclcpp::Node
{
public:
  PriorMapNode() : Node("prior_map_node")
  {
    enable_ = declare_parameter("enabled", false);
    yaml_path_ = declare_parameter("yaml_path", std::string(""));
    frame_id_ = declare_parameter("frame_id", std::string("map"));
    topic_name_ = declare_parameter("topic_name", std::string("map"));

    if (!enable_) {
      RCLCPP_INFO(get_logger(), "prior map disabled, node idle");
      return;
    }

    if (!load()) {
      RCLCPP_ERROR(get_logger(), "prior map not available, planner should fall back");
      return;
    }

    // 与 nav2 map_server 一致：transient_local，缓存最后一条地图消息
    map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      topic_name_, rclcpp::QoS(1).transient_local().reliable());

    nav_msgs::msg::OccupancyGrid msg = map_;
    msg.header.stamp = now();
    map_pub_->publish(msg);

    RCLCPP_INFO(
      get_logger(), "prior map published on '%s': %u x %u @ %.3f m",
      topic_name_.c_str(), map_.info.width, map_.info.height, map_.info.resolution);
  }

  bool load()
  {
    const auto status = nav2_map_server::loadMapFromYaml(yaml_path_, map_);
    if (status != nav2_map_server::LOAD_MAP_SUCCESS) {
      RCLCPP_ERROR(
        get_logger(), "loadMapFromYaml failed (%d): %s",
        static_cast<int>(status), yaml_path_.c_str());
      return false;
    }

    map_.header.frame_id = frame_id_;
    width_ = static_cast<int>(map_.info.width);
    height_ = static_cast<int>(map_.info.height);
    origin_ = Eigen::Vector2d(
      map_.info.origin.position.x, map_.info.origin.position.y);

    const auto & q = map_.info.origin.orientation;
    yaw_ = std::atan2(
      2.0 * (q.w * q.z + q.x * q.y),
      1.0 - 2.0 * (q.y * q.y + q.z * q.z));

    buildDistanceField();
    return true;
  }

void buildDistanceField()
{
  constexpr float kInf = std::numeric_limits<float>::infinity();
  constexpr float kDiag = 1.41421356F;

  // 只把 100（nav2 OCC_GRID_OCCUPIED）作为障碍种子，
  // -1 unknown 不参与距离场，规划器可自行决定如何处理未知区域。
  dist_.assign(map_.data.size(), kInf);
  for (size_t i = 0; i < map_.data.size(); ++i) {
    if (map_.data[i] == 100) {
      dist_[i] = 0.0F;
    }
  }

  auto d = [this](int x, int y) -> float & {
      return dist_[static_cast<size_t>(y) * width_ + x];
    };

  // 前向传播
  for (int y = 0; y < height_; ++y) {
    for (int x = 0; x < width_; ++x) {
      float & c = d(x, y);
      if (x > 0) {
        c = std::min(c, d(x - 1, y) + 1.0F);
      }
      if (y > 0) {
        c = std::min(c, d(x, y - 1) + 1.0F);
        if (x > 0) {
          c = std::min(c, d(x - 1, y - 1) + kDiag);
        }
        if (x + 1 < width_) {
          c = std::min(c, d(x + 1, y - 1) + kDiag);
        }
      }
    }
  }

  // 反向传播
  for (int y = height_ - 1; y >= 0; --y) {
    for (int x = width_ - 1; x >= 0; --x) {
      float & c = d(x, y);
      if (x + 1 < width_) {
        c = std::min(c, d(x + 1, y) + 1.0F);
      }
      if (y + 1 < height_) {
        c = std::min(c, d(x, y + 1) + 1.0F);
        if (x + 1 < width_) {
          c = std::min(c, d(x + 1, y + 1) + kDiag);
        }
        if (x > 0) {
          c = std::min(c, d(x - 1, y + 1) + kDiag);
        }
      }
    }
  }

  // 格数 -> 米
  const float res = map_.info.resolution;
  for (auto & value : dist_) {
    value *= res;
  }
}

bool worldToGrid(double wx, double wy, int & mx, int & my) const
{
  const double dx = wx - origin_.x();
  const double dy = wy - origin_.y();
  const double c = std::cos(yaw_);
  const double s = std::sin(yaw_);
  // world -> grid：先平移，再旋转 -yaw
  const double local_x = c * dx + s * dy;
  const double local_y = -s * dx + c * dy;
  const double res = map_.info.resolution;
  mx = static_cast<int>(std::floor(local_x / res));
  my = static_cast<int>(std::floor(local_y / res));
  return mx >= 0 && mx < width_ && my >= 0 && my < height_;
}

Eigen::Vector2d gridToWorld(int mx, int my) const
{
  const double res = map_.info.resolution;
  const double local_x = (static_cast<double>(mx) + 0.5) * res;
  const double local_y = (static_cast<double>(my) + 0.5) * res;
  const double c = std::cos(yaw_);
  const double s = std::sin(yaw_);
  return Eigen::Vector2d(
    origin_.x() + c * local_x - s * local_y,
    origin_.y() + s * local_x + c * local_y);
}

float distanceAt(int mx, int my) const
{
  if (mx < 0 || mx >= width_ || my < 0 || my >= height_) {
    return -1.0F;
  }
  return dist_[static_cast<size_t>(my) * width_ + mx];
}

double clearance(double wx, double wy) const
{
  int mx = 0;
  int my = 0;
  if (!worldToGrid(wx, wy, mx, my)) {
    return -1.0;
  }
  return static_cast<double>(dist_[static_cast<size_t>(my) * width_ + mx]);
}

private:
  bool enable_{false};
  std::string yaml_path_;
  std::string frame_id_{"map"};
  std::string topic_name_{"map"};

  nav_msgs::msg::OccupancyGrid map_;
  int width_{0};
  int height_{0};
  Eigen::Vector2d origin_{0.0, 0.0};
  double yaw_{0.0};
  std::vector<float> dist_;

  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
};

}  // namespace nav_sfc

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<nav_sfc::PriorMapNode>());
  rclcpp::shutdown();
  return 0;
}
