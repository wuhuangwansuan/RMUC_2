// Copyright 2020 Anshumaan Singh
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// 修改为 nav_sfc 独立库：基于 nav_msgs::OccupancyGrid，不依赖 nav2 costmap。

#ifndef NAV_SFC__FAST_PLANNER__THETA_STAR_HPP_
#define NAV_SFC__FAST_PLANNER__THETA_STAR_HPP_

#include <cstdint>
#include <functional>
#include <limits>
#include <queue>
#include <vector>

#include <Eigen/Core>
#include <nav_msgs/msg/occupancy_grid.hpp>

namespace nav_sfc
{

/** Theta* 规划参数 */
struct ThetaStarOptions
{
  bool allow_unknown{false};         // 是否允许穿过未知格
  double inflation_radius{0.20};     // 障碍膨胀半径 [m]
  double w_euclidean{1.0};           // 欧氏距离代价权重
  double w_heuristic{1.0};           // 启发式权重
  double w_clearance{0.0};           // 离障碍过近的惩罚权重（需要距离场）
  double preferred_clearance{0.35};  // 期望离障距离 [m]
};

/**
 * @brief 基于 OccupancyGrid 的独立 Theta* 库
 *
 * 地图约定：0 = 空闲；>0 = 占据（含 scale 模式的中间值）；-1 = 未知。
 * 距离场下标与 OccupancyGrid.data 一致；不传距离场时只做纯几何规划。
 */
class ThetaStar
{
public:
  explicit ThetaStar(ThetaStarOptions options = {});

  /** 设置/修改规划参数 */
  void setOptions(const ThetaStarOptions & options) {options_ = options;}

  /**
   * @brief 设置规划地图
   * @param map 先验栅格地图
   * @param distance 障碍距离场（可为 nullptr），长度须与 map.data 一致
   * @return 地图有效时返回 true
   */
  bool setMap(
    const nav_msgs::msg::OccupancyGrid & map,
    const std::vector<float> * distance = nullptr);

  /**
   * @brief 执行一次 Theta* 搜索
   * @param start 起点（地图坐标系）
   * @param goal 终点（地图坐标系）
   * @param path 输出路径（地图坐标系，起点在前）
   * @param cancel_checker 可选取消回调，返回 true 时中止规划
   * @return 找到路径返回 true
   */
  bool plan(
    const Eigen::Vector2d & start,
    const Eigen::Vector2d & goal,
    std::vector<Eigen::Vector2d> & path,
    const std::function<bool()> & cancel_checker = {});

  /** 上一次规划展开的节点数（调试用） */
  int nodesOpened() const {return nodes_opened_;}

  /** 当前使用的障碍距离场（调试用） */
  const std::vector<float> & distanceField() const {return distance_;}

private:
  /** 搜索节点：栅格坐标、g/h/f 和父节点 */
  struct Node
  {
    int x{0};
    int y{0};
    int parent{-1};
    double g{std::numeric_limits<double>::infinity()};
    double h{std::numeric_limits<double>::infinity()};
    double f{std::numeric_limits<double>::infinity()};
    bool in_open{false};
  };

  /** 优先队列比较器：按 f 从小到大 */
  struct NodeCompare
  {
    const std::vector<Node> * nodes{nullptr};
    bool operator()(int a, int b) const {return (*nodes)[a].f > (*nodes)[b].f;}
  };

  bool inBounds(int mx, int my) const;                                        // 栅格是否在地图内
  bool worldToGrid(const Eigen::Vector2d & world, int & mx, int & my) const;  // 世界坐标 -> 栅格
  Eigen::Vector2d gridToWorld(int mx, int my) const;                          // 栅格中心 -> 世界坐标
  bool isSafe(int mx, int my) const;                                          // 该格是否允许通行
  double heuristic(int mx, int my) const;                                     // 到终点的启发式代价
  double stepCost(int ax, int ay, int bx, int by) const;                      // 从 a 到 b 的移动代价
  double clearancePenalty(int mx, int my) const;                              // 距离场软惩罚
  bool lineOfSight(int x0, int y0, int x1, int y1) const;                     // Bresenham 视线检查
  int getOrCreateNode(int mx, int my);                                        // 取/建栅格对应节点
  void backtrace(int node_id, std::vector<Eigen::Vector2d> & path) const;     // 回溯路径
  void buildDistanceField();                                                  // 无外部距离场时内部构建

  ThetaStarOptions options_;

  bool has_map_{false};
  int width_{0};
  int height_{0};
  double resolution_{0.05};
  Eigen::Vector2d origin_{0.0, 0.0};
  double yaw_{0.0};
  int start_x_{0};
  int start_y_{0};
  int goal_x_{0};
  int goal_y_{0};

  std::vector<int8_t> occupancy_;
  std::vector<float> distance_;

  std::vector<int> cell_to_node_;  // 栅格索引 -> nodes_ 下标，-1 表示未创建
  std::vector<Node> nodes_;
  std::priority_queue<int, std::vector<int>, NodeCompare> open_;
  int nodes_opened_{0};
};

}  // namespace nav_sfc

#endif  // NAV_SFC__FAST_PLANNER__THETA_STAR_HPP_
