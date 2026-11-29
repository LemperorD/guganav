#include "guga_decision_common/semantic_map.hpp"

#include <cmath>
#include <optional>
#include <vector>

namespace guga_decision_common {
  namespace {
    // 贴地薄片的厚度，米。只为了让它在 RViz 里有个面，不表示隧道高度。
    constexpr double MARKER_THICKNESS{0.01};
  }  // namespace

  SemanticMap::SemanticMap(const rclcpp::NodeOptions& options)
      : rclcpp::Node("semantic_map", options) {
    const auto p0 = declare_parameter<std::vector<double>>(
        "p0", std::vector<double>{});
    const auto p1 = declare_parameter<std::vector<double>>(
        "p1", std::vector<double>{});
    region_.half_width = declare_parameter<double>("half_width", 0.0);
    region_.approach_margin = declare_parameter<double>("approach_margin", 0.0);

    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        "~/semantic_map", rclcpp::QoS(1).transient_local());

    // 保持默认 QoS（Volatile，depth 10）：只发当前值，不补历史。
    tunnelmode_pub_ = create_publisher<std_msgs::msg::UInt8>("~/tunnelmode", 10);

    lookahead_ = declare_parameter<double>("lookahead", 5.0);
    const auto plan_topic = declare_parameter<std::string>("plan_topic",
                                                           "plan");
    plan_sub_ = create_subscription<nav_msgs::msg::Path>(
        plan_topic, rclcpp::QoS(1),
        [this](const nav_msgs::msg::Path::SharedPtr msg) { onPlan(msg); });
    // 参数合法性由 launch 的 load_tunnel 保证，节点不再重复检查。
    region_.p0 = {p0[0], p0[1]};
    region_.p1 = {p1[0], p1[1]};
    RCLCPP_INFO(get_logger(),
                "隧道 (%.2f,%.2f)->(%.2f,%.2f)，半宽 %.2f,提前量 %.2f",
                region_.p0.first, region_.p0.second, region_.p1.first,
                region_.p1.second, region_.half_width, region_.approach_margin);
    timer_ = this->create_wall_timer(std::chrono::milliseconds(500),
                                     [this]() { publishTunnelmode(); });
    publishMarkers();
  }

  void SemanticMap::publishMarkers() {
    // 贴地的薄片：绕 z 轴转到隧道走向，z 方向只留 1 厘米厚度，
    // 所以上下表面始终与 map 的 z 轴垂直，从任何角度看都不倾斜。
    const double dx = region_.p1.first - region_.p0.first;
    const double dy = region_.p1.second - region_.p0.second;
    const double length = std::hypot(dx, dy);
    const double psi = std::atan2(dy, dx);

    visualization_msgs::msg::MarkerArray array;
    visualization_msgs::msg::Marker box;
    box.header.frame_id = "map";
    box.header.stamp = now();
    box.ns = "semantic_map";
    box.id = 0;
    box.type = visualization_msgs::msg::Marker::CUBE;
    box.action = visualization_msgs::msg::Marker::ADD;
    box.pose.position.x = (region_.p0.first + region_.p1.first) / 2.0;
    box.pose.position.y = (region_.p0.second + region_.p1.second) / 2.0;
    box.pose.position.z = MARKER_THICKNESS / 2.0;  // 底面贴地
    box.pose.orientation.x = 0.0;
    box.pose.orientation.y = 0.0;
    box.pose.orientation.z = std::sin(psi / 2.0);
    box.pose.orientation.w = std::cos(psi / 2.0);
    box.scale.x = length;
    box.scale.y = 2.0 * region_.half_width;
    box.scale.z = MARKER_THICKNESS;
    box.color.r = 1.0F;
    box.color.g = 1.0F;
    box.color.b = 0.0F;
    box.color.a = 0.5F;
    array.markers.push_back(box);
    marker_pub_->publish(array);
  }
  void SemanticMap::onPlan(const nav_msgs::msg::Path::SharedPtr msg) {
    path_.clear();
    path_.reserve(msg->poses.size());
    for (const auto& pose : msg->poses) {
      path_.push_back(
          Waypoint2D{pose.pose.position.x, pose.pose.position.y, 0.0});
    }
  }

  void SemanticMap::publishTunnelmode() {
    // 走在路径上、前方 lookahead_ 米内会碰隧道就发 1。路径为空时发 0，
    // 下游据此保持直立，不会因为没收到规划就提前趴下。
    tunnelmode_ = next_morph_trigger(path_, lookahead_).has_value() ? 1 : 0;
    std_msgs::msg::UInt8 msg;
    msg.data = tunnelmode_;
    tunnelmode_pub_->publish(msg);
  }

}  // namespace guga_decision_common
