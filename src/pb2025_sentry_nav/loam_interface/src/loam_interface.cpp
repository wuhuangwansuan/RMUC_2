// Copyright 2025 Lihan Chen
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "loam_interface/loam_interface.hpp"

#include <Eigen/Core>

#include "pcl_ros/transforms.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace loam_interface
{

LoamInterfaceNode::LoamInterfaceNode(const rclcpp::NodeOptions & options)
: Node("loam_interface", options)
{
  this->declare_parameter<std::string>("state_estimation_topic", "Odometry");
  this->declare_parameter<std::string>("registered_scan_topic", "cloud_registered");
  this->declare_parameter<std::string>("odom_frame", "odom");
  this->declare_parameter<std::string>("base_frame", "base_footprint");
  this->declare_parameter<std::string>("lidar_frame", "right_lidar");
  // small_point_lio 的 fix_gravity_direction 会在启动约 3~5s（~30 帧）后修正重力方向，
  // 此前位姿尚未收敛；跳过的帧数太少会使 odom 基线带上 7~25° 的随机偏航
  this->declare_parameter<int>("init_skip_frames", 50);

  this->get_parameter("state_estimation_topic", state_estimation_topic_);
  this->get_parameter("registered_scan_topic", registered_scan_topic_);
  this->get_parameter("odom_frame", odom_frame_);
  this->get_parameter("base_frame", base_frame_);
  this->get_parameter("lidar_frame", lidar_frame_);
  this->get_parameter("init_skip_frames", init_skip_frames_);

  base_frame_to_lidar_initialized_ = false;

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  pcd_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("registered_scan", 5);
  odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("lidar_odometry", 5);

  pcd_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    registered_scan_topic_, 5,
    std::bind(&LoamInterfaceNode::pointCloudCallback, this, std::placeholders::_1));
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    state_estimation_topic_, 5,
    std::bind(&LoamInterfaceNode::odometryCallback, this, std::placeholders::_1));
}

void LoamInterfaceNode::pointCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  if (!base_frame_to_lidar_initialized_)
  {
    return;
  }

  sensor_msgs::msg::PointCloud2::SharedPtr out = std::make_shared<sensor_msgs::msg::PointCloud2>();
  Eigen::Matrix4f tf_matrix = Eigen::Matrix4f::Identity();
  pcl_ros::transformAsMatrix(tf_map_to_lidar_odom_, tf_matrix);
  pcl_ros::transformPointCloud(tf_matrix, *msg, *out);
  out->header.frame_id = odom_frame_;
  pcd_pub_->publish(*out);
}

void LoamInterfaceNode::odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
  // NOTE: Input odometry message is based on the `lidar_odom`
  // Here we transform it to the `odom` frame
  // LIO 当前位姿：T_lidar_odom <- lidar_frame
  tf2::Transform tf_lidar_odom_to_lidar;
  tf2::fromMsg(msg->pose.pose, tf_lidar_odom_to_lidar);

  if (!base_frame_to_lidar_initialized_)
  {
    // 跳过 LIO 启动收敛期（前 init_skip_frames_ 帧位姿未稳定，见构造函数注释）
    if (++odom_frame_count_ <= init_skip_frames_)
    {
      return;
    }
    try {
      auto tf_stamped = tf_buffer_->lookupTransform(
        base_frame_, lidar_frame_, msg->header.stamp, rclcpp::Duration::from_seconds(0.5));
      tf2::Transform tf_base_frame_to_lidar;
      tf2::fromMsg(tf_stamped.transform, tf_base_frame_to_lidar);
      tf_odom_to_lidar_odom_ = tf_base_frame_to_lidar;
      // 记录初始位姿的逆，保证 t0 时刻输出严格为单位阵
      tf_lidar_odom_init_inv_ = tf_lidar_odom_to_lidar.inverse();
      // 点云：从 lidar_odom 系变到以初始 base_footprint 为原点的 odom 系
      tf_map_to_lidar_odom_ = tf_odom_to_lidar_odom_ * tf_lidar_odom_init_inv_;
      base_frame_to_lidar_initialized_ = true;
      RCLCPP_INFO(
        this->get_logger(), "Initialized after %d frames (skip %d)",
        odom_frame_count_, init_skip_frames_);
    } catch (tf2::TransformException & ex) {
      RCLCPP_WARN(this->get_logger(), "TF lookup failed: %s Retrying...", ex.what());
      return;
    }
  }

  // T_new_odom <- base_frame = ext * T0^-1 * T(t) * ext^-1
  // 初始时刻 T(t) = T0，结果为单位阵，即 base_footprint 与 odom 原点重合
  tf2::Transform tf_odom_to_basefoot = tf_map_to_lidar_odom_ * tf_lidar_odom_to_lidar *
    tf_odom_to_lidar_odom_.inverse();

  nav_msgs::msg::Odometry out;
  out.header.stamp = msg->header.stamp;
  out.header.frame_id = odom_frame_;
  out.child_frame_id = base_frame_;//这里的里程计应该已经换算到base_footprint在odom系下了。所以将师长的lidar_frame_改为base_frame_

  const auto & origin = tf_odom_to_basefoot.getOrigin();
  out.pose.pose.position.x = origin.x();
  out.pose.pose.position.y = origin.y();
  out.pose.pose.position.z = origin.z();
  out.pose.pose.orientation = tf2::toMsg(tf_odom_to_basefoot.getRotation());

  geometry_msgs::msg::TransformStamped tf_msg;
  tf_msg.header.stamp = msg->header.stamp;
  tf_msg.header.frame_id = odom_frame_;
  tf_msg.child_frame_id = base_frame_;
  tf_msg.transform.translation.x = origin.x();
  tf_msg.transform.translation.y = origin.y();
  tf_msg.transform.translation.z = origin.z();
  tf_msg.transform.rotation = tf2::toMsg(tf_odom_to_basefoot.getRotation());

  tf_broadcaster_->sendTransform(tf_msg);
  odom_pub_->publish(out);
}

}  // namespace loam_interface

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(loam_interface::LoamInterfaceNode)
