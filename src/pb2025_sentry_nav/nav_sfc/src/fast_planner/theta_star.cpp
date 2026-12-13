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

#include "fast_planner/theta_star.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace nav_sfc
{

ThetaStar::ThetaStar(ThetaStarOptions options)
: options_(options), open_(NodeCompare{&nodes_})
{
}

bool ThetaStar::setMap(
  const nav_msgs::msg::OccupancyGrid & map,
  const std::vector<float> * distance)
{
  if (map.info.width == 0 || map.info.height == 0 || map.info.resolution <= 0.0) {
    return false;
  }

  width_ = static_cast<int>(map.info.width);
  height_ = static_cast<int>(map.info.height);
  resolution_ = map.info.resolution;
  origin_ = Eigen::Vector2d(map.info.origin.position.x, map.info.origin.position.y);

  const auto & q = map.info.origin.orientation;
  yaw_ = std::atan2(
    2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z));

  occupancy_ = map.data;
  distance_.clear();
  if (distance != nullptr && distance->size() == occupancy_.size()) {
    distance_ = *distance;
  }
  if (distance_.empty()) {
    buildDistanceField();
  }

  cell_to_node_.assign(occupancy_.size(), -1);
  nodes_.clear();
  has_map_ = true;
  return true;
}

bool ThetaStar::plan(
  const Eigen::Vector2d & start,
  const Eigen::Vector2d & goal,
  std::vector<Eigen::Vector2d> & path,
  const std::function<bool()> & cancel_checker)
{
  path.clear();
  if (!has_map_) {
    return false;
  }

  int sx = 0;
  int sy = 0;
  int gx = 0;
  int gy = 0;
  if (!worldToGrid(start, sx, sy) || !worldToGrid(goal, gx, gy)) {
    return false;
  }

  start_x_ = sx;
  start_y_ = sy;
  goal_x_ = gx;
  goal_y_ = gy;

  if (!isSafe(sx, sy) || !isSafe(gx, gy)) {
    return false;
  }

  nodes_.clear();
  cell_to_node_.assign(occupancy_.size(), -1);
  open_ = std::priority_queue<int, std::vector<int>, NodeCompare>(NodeCompare{&nodes_});
  nodes_opened_ = 0;

  const int start_id = getOrCreateNode(sx, sy);
  nodes_[start_id].g = 0.0;
  nodes_[start_id].h = heuristic(sx, sy);
  nodes_[start_id].f = nodes_[start_id].h;
  nodes_[start_id].in_open = true;
  open_.push(start_id);

  static constexpr int kMoves[8][2] = {
    {1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};

  int iter = 0;
  while (!open_.empty()) {
    const int curr_id = open_.top();
    open_.pop();
    if (!nodes_[curr_id].in_open) {
      continue;  // 队列中的旧条目
    }
    nodes_[curr_id].in_open = false;
    const Node curr = nodes_[curr_id];  // 拷贝，避免 nodes_ 扩容后引用失效
    ++nodes_opened_;

    if (cancel_checker && ++iter % 1000 == 0 && cancel_checker()) {
      return false;
    }

    if (curr.x == gx && curr.y == gy) {
      backtrace(curr_id, path);
      return true;
    }

    for (const auto & move : kMoves) {
      const int nx = curr.x + move[0];
      const int ny = curr.y + move[1];
      if (!inBounds(nx, ny) || !isSafe(nx, ny)) {
        continue;
      }

      const int next_id = getOrCreateNode(nx, ny);
      Node & next = nodes_[next_id];

      int parent_id = curr_id;
      double candidate = curr.g + stepCost(curr.x, curr.y, nx, ny);

      // Theta*：若祖父节点到邻居有视线，则直接接到祖父节点
      if (curr.parent >= 0) {
        const Node & par = nodes_[curr.parent];
        if (lineOfSight(par.x, par.y, nx, ny)) {
          const double via_parent = par.g + stepCost(par.x, par.y, nx, ny);
          if (via_parent < candidate) {
            candidate = via_parent;
            parent_id = curr.parent;
          }
        }
      }

      if (candidate < next.g) {
        next.g = candidate;
        next.h = heuristic(nx, ny);
        next.f = candidate + next.h;
        next.parent = parent_id;
        if (!next.in_open) {
          next.in_open = true;
          open_.push(next_id);
        }
      }
    }
  }

  return false;
}

bool ThetaStar::inBounds(int mx, int my) const
{
  return mx >= 0 && mx < width_ && my >= 0 && my < height_;
}

bool ThetaStar::worldToGrid(const Eigen::Vector2d & world, int & mx, int & my) const
{
  const double dx = world.x() - origin_.x();
  const double dy = world.y() - origin_.y();
  const double c = std::cos(yaw_);
  const double s = std::sin(yaw_);
  const double local_x = c * dx + s * dy;
  const double local_y = -s * dx + c * dy;
  mx = static_cast<int>(std::floor(local_x / resolution_));
  my = static_cast<int>(std::floor(local_y / resolution_));
  return inBounds(mx, my);
}

Eigen::Vector2d ThetaStar::gridToWorld(int mx, int my) const
{
  const double local_x = (static_cast<double>(mx) + 0.5) * resolution_;
  const double local_y = (static_cast<double>(my) + 0.5) * resolution_;
  const double c = std::cos(yaw_);
  const double s = std::sin(yaw_);
  return Eigen::Vector2d(
    origin_.x() + c * local_x - s * local_y,
    origin_.y() + s * local_x + c * local_y);
}

bool ThetaStar::isSafe(int mx, int my) const
{
  const size_t idx = static_cast<size_t>(my) * width_ + mx;
  const int8_t value = occupancy_[idx];
  if (value > 0) {
    return false;  // 占据（含 1~99 的中间值）
  }
  if (value < 0) {
    return options_.allow_unknown;  // 未知
  }

  // 起点/终点处在膨胀带内也允许，否则贴墙时永远规划失败
  if ((mx == start_x_ && my == start_y_) || (mx == goal_x_ && my == goal_y_)) {
    return true;
  }

  // 空闲格：必须离最近障碍大于膨胀半径
  return distance_.empty() || distance_[idx] > options_.inflation_radius;
}

double ThetaStar::heuristic(int mx, int my) const
{
  return options_.w_heuristic * std::hypot(mx - goal_x_, my - goal_y_) * resolution_;
}

double ThetaStar::stepCost(int ax, int ay, int bx, int by) const
{
  const double euclid = std::hypot(ax - bx, ay - by) * resolution_;
  return options_.w_euclidean * euclid + clearancePenalty(bx, by);
}

double ThetaStar::clearancePenalty(int mx, int my) const
{
  if (distance_.empty() || options_.w_clearance <= 0.0) {
    return 0.0;
  }
  const double d = distance_[static_cast<size_t>(my) * width_ + mx];
  const double missing = options_.preferred_clearance - d;
  return missing > 0.0 ? options_.w_clearance * missing : 0.0;
}

bool ThetaStar::lineOfSight(int x0, int y0, int x1, int y1) const
{
  const int dx = std::abs(x1 - x0);
  const int dy = std::abs(y1 - y0);
  const int sx = (x0 < x1) ? 1 : -1;
  const int sy = (y0 < y1) ? 1 : -1;
  int cx = x0;
  int cy = y0;
  int err = dx - dy;

  while (cx != x1 || cy != y1) {
    if (!isSafe(cx, cy)) {
      return false;
    }

    const int e2 = 2 * err;
    if (e2 > -dy && e2 <= dx) {
      // 对角移动时检查两个相邻格，避免切角
      if (!isSafe(cx + sx, cy) || !isSafe(cx, cy + sy)) {
        return false;
      }
      cx += sx;
      cy += sy;
      err += dx - dy;
    } else if (e2 > -dy) {
      cx += sx;
      err -= dy;
    } else {
      cy += sy;
      err += dx;
    }
  }

  return isSafe(x1, y1);
}

int ThetaStar::getOrCreateNode(int mx, int my)
{
  int & id = cell_to_node_[static_cast<size_t>(my) * width_ + mx];
  if (id < 0) {
    id = static_cast<int>(nodes_.size());
    Node node;
    node.x = mx;
    node.y = my;
    nodes_.push_back(node);
  }
  return id;
}

void ThetaStar::backtrace(int node_id, std::vector<Eigen::Vector2d> & path) const
{
  path.clear();
  for (int id = node_id; id >= 0; id = nodes_[id].parent) {
    path.push_back(gridToWorld(nodes_[id].x, nodes_[id].y));
  }
  std::reverse(path.begin(), path.end());
}

void ThetaStar::buildDistanceField()
{
  constexpr float kInf = std::numeric_limits<float>::infinity();
  constexpr float kDiag = 1.41421356F;

  distance_.assign(occupancy_.size(), kInf);
  for (size_t i = 0; i < occupancy_.size(); ++i) {
    if (occupancy_[i] > 0) {
      distance_[i] = 0.0F;
    }
  }

  auto d = [this](int x, int y) -> float & {
      return distance_[static_cast<size_t>(y) * width_ + x];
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
  const float res = static_cast<float>(resolution_);
  for (auto & value : distance_) {
    value *= res;
  }
}

}  // namespace nav_sfc
