#ifndef _GRID_MAP_H
#define _GRID_MAP_H

// ============================================================================
// rog_map 适配层（EGO-planner ROS2）
//
// EGO-planner 全流程只用到 GridMap 的两个查询：
//   - getResolution()
//   - getInflateOccupancy(Eigen::Vector3d)
//       -1 : 出图（上游语义：转 bool 为 true，视为障碍）
//        0 : 自由
//        1 : 膨胀占据
// FSM 的 checkCollisionCallback 还会调用 getOdomDepthTimeout()：
// 本工程没有深度相机，恒返回 false。
//
// 地图构建完全由进程内的 rog_map::ROGMap（rog_map_node_core）负责，
// 本类不订阅任何话题、不开定时器、不做 raycast。
// ============================================================================

#include <Eigen/Eigen>
#include <memory>

#include <rclcpp/rclcpp.hpp>

// rog_map 的 common_lib.hpp 用 ROOT_DIR 拼日志目录；消费者没定义时给默认值
#ifndef ROOT_DIR
#define ROOT_DIR "./"
#endif

#include <rog_map/prob_map.h>

class GridMap
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  typedef std::shared_ptr<GridMap> Ptr;

  GridMap() = default;
  ~GridMap() = default;

  /// 兼容上游接口：不再建图，只保存节点指针（当前未使用）
  void initMap(const rclcpp::Node::SharedPtr &node) { node_ = node; }

  /// 注入进程内 ROGMap（ROGMap 继承 ProbMap，可直接隐式转换）
  void bindMap(const rog_map::ProbMap::Ptr &map) { map_ = map; }

  bool hasMap() const { return static_cast<bool>(map_); }

  /// 未知栅格是否当障碍；竞赛环境建议 true
  void setUnknownAsOccupied(bool enable) { unknown_as_occupied_ = enable; }

  inline double getResolution() const
  {
    return map_ ? map_->getResolution() : 0.1;
  }

  inline int getInflateOccupancy(const Eigen::Vector3d &pos) const
  {
    if (!map_)
      return 0;

    const rog_map::Vec3f q(pos.x(), pos.y(), pos.z());
    switch (map_->getInfGridType(q))
    {
    case rog_map::GridType::OCCUPIED:
      return 1;
    case rog_map::GridType::KNOWN_FREE:
      return 0;
    case rog_map::GridType::UNKNOWN:
      return unknown_as_occupied_ ? 1 : 0;
    case rog_map::GridType::OUT_OF_MAP:
    default:
      return -1;
    }
  }

  /// 没有深度相机；地图/里程计超时由 rog_map 的 odom_timeout 处理
  bool getOdomDepthTimeout() const { return false; }

  /// 兼容上游少量接口（当前规划器未使用）
  Eigen::Vector3d getOrigin() const
  {
    return map_ ? Eigen::Vector3d(map_->getLocalMapOrigin()) : Eigen::Vector3d::Zero();
  }

  Eigen::Vector3d getSize() const
  {
    return map_ ? Eigen::Vector3d(map_->getLocalMapSize()) : Eigen::Vector3d::Zero();
  }

private:
  rclcpp::Node::SharedPtr node_;
  rog_map::ProbMap::Ptr map_;
  bool unknown_as_occupied_{true};
};

#endif // _GRID_MAP_H
