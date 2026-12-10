#pragma once

#include <chrono>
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
#include <std_msgs/msg/float32.hpp>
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

    // 决定底盘控制权。接近隧道且变形尚未完成时交给电控(1)，其余情况
    // 交回上位机(2)。roll 无效或过期时不允许锁住底盘。
    std::uint8_t chassisControllable(bool near_tunnel, uint8_t tunnel_mode,
                                     double roll_position,
                                     double folded_roll_threshold);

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
    // 基于当前位置、roll 反馈统一决定底盘控制权。
    void publishChassisState();
    // 缓存全局路径，供定时器里的前瞻使用。
    void onPlan(const nav_msgs::msg::Path::SharedPtr msg);
    void onRollPosition(const std_msgs::msg::Float32::SharedPtr msg);
    uint8_t tunnelmode_{0};
    double near_distance_{1.0};  // 距隧道边界多近算“接近”，米
    double folded_roll_threshold_rad_{-80.0 * 3.14159265358979323846 / 180.0};
    double roll_timeout_sec_{0.5};
    std::optional<double> roll_position_;
    std::chrono::steady_clock::time_point last_roll_time_{};
    std::string map_frame_{"map"};
    std::string base_frame_{"base_footprint"};
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr near_pub_;
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr chassis_pub_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr roll_sub_;
    double lookahead_{5.0};
    SemanticRegion region_;
    std::vector<Waypoint2D> path_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr chassis_timer_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_sub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
        marker_pub_;
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr tunnelmode_pub_;
  };

}  // namespace guga_decision_common
