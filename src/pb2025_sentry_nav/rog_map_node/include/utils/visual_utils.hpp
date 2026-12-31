#pragma once

#include "utils/common_lib.hpp"

#include <rclcpp/rclcpp.hpp>

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <cmath>
#include <string>

namespace rog_map {
    /// 可视化时间戳。纯工具函数不持有节点，由 ROS 层每帧写入 node->now()。
    inline builtin_interfaces::msg::Time &vizStamp() {
        static builtin_interfaces::msg::Time s;
        return s;
    }

    /// 可视化坐标系，由 ROS 层按参数写入。
    inline std::string &vizFrameId() {
        static std::string f = "world";
        return f;
    }

    class Color : public std_msgs::msg::ColorRGBA {
    public:
        Color() : std_msgs::msg::ColorRGBA() {}

        Color(int hex_color) {
            int _r = (hex_color >> 16) & 0xFF;
            int _g = (hex_color >> 8) & 0xFF;
            int _b = hex_color & 0xFF;
            r = static_cast<double>(_r) / 255.0;
            g = static_cast<double>(_g) / 255.0;
            b = static_cast<double>(_b) / 255.0;
        }

        Color(Color c, double alpha) {
            r = c.r;
            g = c.g;
            b = c.b;
            a = alpha;
        }

        Color(double red, double green, double blue) : Color(red, green, blue, 1.0) {
            r = red > 1.0 ? red / 255.0 : red;
            g = green > 1.0 ? green / 255.0 : green;
            b = blue > 1.0 ? blue / 255.0 : blue;
        }

        Color(double red, double green, double blue, double alpha) : Color() {
            r = red > 1.0 ? red / 255.0 : red;
            g = green > 1.0 ? green / 255.0 : green;
            b = blue > 1.0 ? blue / 255.0 : blue;
            a = alpha;
        }

        static const Color White() { return Color(1.0, 1.0, 1.0); }

        static const Color Black() { return Color(0.0, 0.0, 0.0); }

        static const Color Gray() { return Color(0.5, 0.5, 0.5); }

        static const Color Red() { return Color(1.0, 0.0, 0.0); }

        static const Color Green() { return Color(0.0, 0.96, 0.0); }

        static const Color Blue() { return Color(0.0, 0.0, 1.0); }

        static const Color SteelBlue() { return Color(0.4, 0.7, 1.0); }

        static const Color Yellow() { return Color(1.0, 1.0, 0.0); }

        static Color Orange() { return Color(1.0, 0.5, 0.0); }

        static const Color Purple() { return Color(0.5, 0.0, 1.0); }

        static const Color Chartreuse() { return Color(0.5, 1.0, 0.0); }

        static const Color Teal() { return Color(0.0, 1.0, 1.0); }

        static const Color Pink() { return Color(1.0, 0.0, 0.5); }
    };

    /* 内部工具：把盒子 8 个角以 LINE_STRIP 顺序填进 marker（与原实现一致） */
    inline void appendBoundingBox(visualization_msgs::msg::Marker &line_strip,
                                  const Vec3f &box_min,
                                  const Vec3f &box_max,
                                  const std::string &ns,
                                  const Color &color,
                                  const double &size_x,
                                  const double &alpha) {
        const Vec3f half = (box_max - box_min) / 2;
        const Vec3f center = (box_min + box_max) / 2;
        const double width = half.x();
        const double length = half.y();
        const double height = half.z();

        line_strip.header.stamp = vizStamp();
        line_strip.header.frame_id = vizFrameId();
        line_strip.action = visualization_msgs::msg::Marker::ADD;
        line_strip.ns = ns;
        line_strip.pose.orientation.w = 1.0;
        line_strip.id = 0;   // unique id, useful when multiple markers exist
        line_strip.type = visualization_msgs::msg::Marker::LINE_STRIP;
        line_strip.scale.x = size_x;
        line_strip.color = color;
        line_strip.color.a = alpha;   // 不透明度，设 0 则全透明

        geometry_msgs::msg::Point p[8];
        p[0].x = center(0) - width; p[0].y = center(1) + length; p[0].z = center(2) + height;
        p[1].x = center(0) - width; p[1].y = center(1) - length; p[1].z = center(2) + height;
        p[2].x = center(0) - width; p[2].y = center(1) - length; p[2].z = center(2) - height;
        p[3].x = center(0) - width; p[3].y = center(1) + length; p[3].z = center(2) - height;
        p[4].x = center(0) + width; p[4].y = center(1) + length; p[4].z = center(2) - height;
        p[5].x = center(0) + width; p[5].y = center(1) - length; p[5].z = center(2) - height;
        p[6].x = center(0) + width; p[6].y = center(1) - length; p[6].z = center(2) + height;
        p[7].x = center(0) + width; p[7].y = center(1) + length; p[7].z = center(2) + height;

        // LINE_STRIP 只连接相邻两点，先按顺序连一圈，再补上竖边
        for (int i = 0; i < 8; i++) {
            line_strip.points.push_back(p[i]);
        }
        line_strip.points.push_back(p[0]);
        line_strip.points.push_back(p[3]);
        line_strip.points.push_back(p[2]);
        line_strip.points.push_back(p[5]);
        line_strip.points.push_back(p[6]);
        line_strip.points.push_back(p[1]);
        line_strip.points.push_back(p[0]);
        line_strip.points.push_back(p[7]);
        line_strip.points.push_back(p[4]);
    }

/* ---------------------------------------------------------------------------
 * Type A：直接通过 publisher 发布 marker
 * ------------------------------------------------------------------------- */
    inline void visualizeText(const rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr &pub,
                              const std::string &ns,
                              const std::string &text,
                              const Vec3f &position,
                              const Color &c,
                              const double &size,
                              const int &id = -1) {
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = vizFrameId();
        marker.header.stamp = vizStamp();
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.orientation.w = 1.0;
        marker.ns = ns;
        if (id >= 0) {
            marker.id = id;
        } else {
            static int auto_id = 0;
            marker.id = auto_id++;
        }
        marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        marker.scale.z = size;
        marker.color = c;
        marker.text = text;
        marker.pose.position.x = position.x();
        marker.pose.position.y = position.y();
        marker.pose.position.z = position.z();
        marker.pose.orientation.w = 1.0;
        visualization_msgs::msg::MarkerArray arr;
        arr.markers.push_back(marker);
        if (pub) {
            pub->publish(arr);
        }
    }

    inline void visualizePoint(const rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr &pub,
                               const Vec3f &pt,
                               Color color = Color::Pink(),
                               std::string ns = "pt",
                               double size = 0.1, int id = -1,
                               const bool &print_ns = true) {
        if (std::isnan(pt.x()) || std::isnan(pt.y()) || std::isnan(pt.z())) {
            return;
        }
        visualization_msgs::msg::MarkerArray mkr_arr;
        visualization_msgs::msg::Marker marker_ball;
        static int cnt = 0;

        marker_ball.header.frame_id = vizFrameId();
        marker_ball.header.stamp = vizStamp();
        marker_ball.ns = ns;
        marker_ball.id = id >= 0 ? id : cnt++;
        marker_ball.action = visualization_msgs::msg::Marker::ADD;
        marker_ball.pose.orientation.w = 1.0;
        marker_ball.type = visualization_msgs::msg::Marker::SPHERE;
        marker_ball.scale.x = size;
        marker_ball.scale.y = size;
        marker_ball.scale.z = size;
        marker_ball.color = color;

        geometry_msgs::msg::Point p;
        p.x = pt.x();
        p.y = pt.y();
        p.z = pt.z();
        marker_ball.pose.position = p;
        mkr_arr.markers.push_back(marker_ball);

        if (print_ns) {
            visualization_msgs::msg::Marker marker;
            marker.header.frame_id = vizFrameId();
            marker.header.stamp = vizStamp();
            marker.action = visualization_msgs::msg::Marker::ADD;
            marker.pose.orientation.w = 1.0;
            marker.ns = ns + "_text";
            if (id >= 0) {
                marker.id = id;
            } else {
                static int text_id = 0;
                marker.id = text_id++;
            }
            marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
            marker.scale.z = 0.6;
            marker.color = color;
            marker.text = ns;
            marker.pose.position.x = pt.x();
            marker.pose.position.y = pt.y();
            marker.pose.position.z = pt.z() + 0.5;
            marker.pose.orientation.w = 1.0;
            mkr_arr.markers.push_back(marker);
        }

        if (pub) {
            pub->publish(mkr_arr);
        }
    }

    inline void visualizeBoundingBox(const rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr &pub,
                                     const Vec3f &box_min,
                                     const Vec3f &box_max,
                                     const string &ns,
                                     const Color &color,
                                     const double &size_x = 0.1,
                                     const double &alpha = 1.0,
                                     const bool &print_ns = true) {
        (void) print_ns;
        visualization_msgs::msg::MarkerArray mkrarr;
        visualization_msgs::msg::Marker line_strip;
        appendBoundingBox(line_strip, box_min, box_max, ns, color, size_x, alpha);
        mkrarr.markers.push_back(line_strip);
        if (pub) {
            pub->publish(mkrarr);
        }
    }

/* ---------------------------------------------------------------------------
 * Type B：把 marker 累加到 MarkerArray，由调用方统一发布
 * ------------------------------------------------------------------------- */
    inline void visualizeText(visualization_msgs::msg::MarkerArray &mkr_arr,
                              const std::string &ns,
                              const std::string &text,
                              const Vec3f &position,
                              const Color &c = Color::White(),
                              const double &size = 0.6,
                              const int &id = -1) {
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = vizFrameId();
        marker.header.stamp = vizStamp();
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.orientation.w = 1.0;
        marker.ns = ns;
        if (id >= 0) {
            marker.id = id;
        } else {
            static int auto_id = 0;
            marker.id = auto_id++;
        }
        marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        marker.scale.z = size;
        marker.color = c;
        marker.text = text;
        marker.pose.position.x = position.x();
        marker.pose.position.y = position.y();
        marker.pose.position.z = position.z();
        marker.pose.orientation.w = 1.0;
        mkr_arr.markers.push_back(marker);
    }

    inline void visualizePoint(visualization_msgs::msg::MarkerArray &mkr_arr,
                               const Vec3f &pt,
                               Color color = Color::Pink(),
                               std::string ns = "pt",
                               double size = 0.1, int id = -1,
                               const bool &print_ns = true) {
        if (std::isnan(pt.x()) || std::isnan(pt.y()) || std::isnan(pt.z())) {
            return;
        }
        visualization_msgs::msg::Marker marker_ball;
        static int cnt = 0;

        marker_ball.header.frame_id = vizFrameId();
        marker_ball.header.stamp = vizStamp();
        marker_ball.ns = ns;
        marker_ball.id = id >= 0 ? id : cnt++;
        marker_ball.action = visualization_msgs::msg::Marker::ADD;
        marker_ball.pose.orientation.w = 1.0;
        marker_ball.type = visualization_msgs::msg::Marker::SPHERE;
        marker_ball.scale.x = size;
        marker_ball.scale.y = size;
        marker_ball.scale.z = size;
        marker_ball.color = color;

        geometry_msgs::msg::Point p;
        p.x = pt.x();
        p.y = pt.y();
        p.z = pt.z();
        marker_ball.pose.position = p;
        mkr_arr.markers.push_back(marker_ball);

        if (print_ns) {
            visualization_msgs::msg::Marker marker;
            marker.header.frame_id = vizFrameId();
            marker.header.stamp = vizStamp();
            marker.action = visualization_msgs::msg::Marker::ADD;
            marker.pose.orientation.w = 1.0;
            marker.ns = ns + "_text";
            if (id >= 0) {
                marker.id = id;
            } else {
                static int text_id = 0;
                marker.id = text_id++;
            }
            marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
            marker.scale.z = 0.6;
            marker.color = color;
            marker.text = ns;
            marker.pose.position.x = pt.x();
            marker.pose.position.y = pt.y();
            marker.pose.position.z = pt.z() + 0.5;
            marker.pose.orientation.w = 1.0;
            mkr_arr.markers.push_back(marker);
        }
    }

    inline void visualizeBoundingBox(visualization_msgs::msg::MarkerArray &mkrarr,
                                     const Vec3f &box_min,
                                     const Vec3f &box_max,
                                     const string &ns,
                                     const Color &color,
                                     const double &size_x = 0.1,
                                     const double &alpha = 1.0,
                                     const bool &print_ns = true) {
        (void) print_ns;
        visualization_msgs::msg::Marker line_strip;
        appendBoundingBox(line_strip, box_min, box_max, ns, color, size_x, alpha);
        mkrarr.markers.push_back(line_strip);
    }

}
