#pragma once

#include <cstdint>
#include <optional>
#include <rclcpp/timer.hpp>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <nav_msgs/msg/path.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "guga_decision_common/waypoint_navigator.hpp"

namespace guga_decision_common {

  // 一条隧道。字段由 launch 校验后通过参数传入，本类不再做合法性检查。
  struct SemanticRegion {
    std::pair<double, double> p0{0.0, 0.0};
    std::pair<double, double> p1{0.0, 0.0};
    double half_width{0.0};       // 横向半宽，米
    double approach_margin{0.0};  // 进入前多少米开始准备，米
  };

  // 前瞻结果：命中的区域，以及从路径起点算起的弧长。
  struct Trigger {
    const SemanticRegion* region{nullptr};
    double distance{0.0};
  };

  // 几何辅助。与 ROS 无关，便于单独做单元测试。
  namespace geometry {

    // 点到线段的距离，米。两端点重合时退化为点到点。
    double pointToSegmentDistance(double px, double py,
                                  const std::pair<double, double>& a,
                                  const std::pair<double, double>& b);

    // 到区域边界的距离，米。点在隧道内时为 0。
    double regionDistance(const SemanticRegion& region, double x, double y);

  }  // namespace geometry

  class SemanticMap : public rclcpp::Node {
  public:
    explicit SemanticMap(
        const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
    // 沿路径前瞻，返回首次进入隧道的点与弧长。已在隧道内返回距离 0；
    // 前瞻范围内没遇到返回空。
    std::optional<Trigger> next_morph_trigger(
        const std::vector<Waypoint2D>& path, double lookahead) const;

  private:
    // 发布一条贴地薄片，用于在 RViz 里核对位置。
    void publishMarkers();
    void publishTunnelmode();
    // 基于机器人当前位置（TF map->base）判断是否非常接近隧道；与路径无关。
    void publishNearTunnel();
    // 缓存全局路径，供定时器里的前瞻使用。
    void onPlan(const nav_msgs::msg::Path::SharedPtr msg);
    uint8_t tunnelmode_{0};
    double near_distance_{1.0};               // 距隧道边界多近算“接近”，米
    std::string map_frame_{"map"};
    std::string base_frame_{"base_footprint"};
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr near_pub_;
    double lookahead_{5.0};
    SemanticRegion region_;
    std::vector<Waypoint2D> path_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_sub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
        marker_pub_;
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr tunnelmode_pub_;
  };

}  // namespace guga_decision_common
