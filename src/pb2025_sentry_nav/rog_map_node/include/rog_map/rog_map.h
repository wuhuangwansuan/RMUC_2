/**
* This file is part of ROG-Map
*
* Copyright 2024 Yunfan REN, MaRS Lab, University of Hong Kong, <mars.hku.hk>
* Developed by Yunfan REN <renyf at connect dot hku dot hk>
* for more information see <https://github.com/hku-mars/ROG-Map>.
* If you use this code, please cite the respective publications as
* listed on the above website.
*
* ROG-Map is free software: you can redistribute it and/or modify
* it under the terms of the GNU Lesser General Public License as published by
* the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* ROG-Map is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU Lesser General Public License
* along with ROG-Map. If not, see <http://www.gnu.org/licenses/>.
*/

#pragma once

#include <rog_map/prob_map.h>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include <utils/common_lib.hpp>
#include <utils/visual_utils.hpp>

#include <atomic>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>

namespace rog_map {
    using namespace std;

    typedef pcl::PointXYZINormal PointType;
    typedef pcl::PointCloud<PointType> PointCloudXYZIN;

    /**
     * ROGMap（ROS2）
     *
     * 与 ROS1 版本的差异：
     *   - 构造参数从 ros::NodeHandle 改成 (rclcpp::Node*, Config)
     *   - 定时器换成 rclcpp::TimerBase，用 wall timer
     *   - dynamic_reconfigure 被移除，可视化范围改用 Config::visualization_range
     *   - TF 广播默认关闭（publish_tf），避免和外部 TF 树冲突
     *
     * 线程模型：点云/里程计回调只做“入队”，真正的建图在 update_timer_ 回调里执行，
     * 由 MultiThreadedExecutor 保证与订阅回调不在同一线程（和 ROS1 的 AsyncSpinner 等价）。
     */
    class ROGMap : public ProbMap {
    public:
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        typedef shared_ptr<ROGMap> Ptr;

        /// @param node 生命周期必须长于本对象
        ROGMap(rclcpp::Node *node, const Config &cfg);

        ~ROGMap() = default;

        bool isLineFree(const Vec3f &start_pt, const Vec3f &end_pt,
                        const double &max_dis = 999999,
                        const vec_Vec3i &neighbor_list = vec_Vec3i{}) const;

        bool isLineFree(const Vec3f &start_pt, const Vec3f &end_pt,
                        Vec3f &free_local_goal, const double &max_dis = 999999,
                        const vec_Vec3i &neighbor_list = vec_Vec3i{}) const;

        bool isLineFree(const Vec3f &start_pt, const Vec3f &end_pt,
                        const bool &use_inf_map = false,
                        const bool &use_unk_as_occ = false) const;

        /// 手动喂数据接口（cfg.ros_callback_en 必须为 false）
        void updateMap(const PointCloud &cloud, const Pose &pose);

        RobotState getRobotState() const;

        const Config &config() const { return cfg_; }
    private:
        rclcpp::Node *node_{nullptr};

        RobotState robot_state_;

        struct ROSCallback {
            rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub;
            rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub;
            std::atomic<int> unfinished_frame_cnt{0};
            Pose pc_pose;
            PointCloud pc;
            rclcpp::TimerBase::SharedPtr update_timer;
            std::mutex updete_lock;
        } rc_;

        struct VisualizeMap {
            rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr occ_pub, unknown_pub,
                    occ_inf_pub, unknown_inf_pub, frontier_pub,
                    esdf_pub, esdf_neg_pub, esdf_occ_pub;
            rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr mkr_arr_pub;
            visualization_msgs::msg::MarkerArray mkr_arr;
            rclcpp::TimerBase::SharedPtr viz_timer;
        } vm_;

        std::ofstream time_log_file_, map_info_log_file_;

        std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

        void updateRobotState(const Pose &pose);

        void odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &odom_msg);

        void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &cloud_msg);

        void updateCallback();

        // 输出 PointXYZI：intensity = 该点相对 base_footprint（robot_state_.p）的 z 高度差
        void vecEVec3fToPC2(const vec_E<Vec3f> &points, sensor_msgs::msg::PointCloud2 &cloud);

        void vizCallback();
    };
}
