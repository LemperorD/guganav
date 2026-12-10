#include "guga_decision_common/semantic_map.hpp"

#include <chrono>
#include <cmath>
#include <optional>
#include <vector>

#include <tf2/exceptions.h>
#include <tf2/time.h>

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
    tunnelmode_pub_ = create_publisher<std_msgs::msg::UInt8>("~/tunnelmode",
                                                             10);
    near_pub_ = create_publisher<std_msgs::msg::Bool>("~/near_tunnel", 10);
    chassis_pub_ = create_publisher<std_msgs::msg::UInt8>(
        "~/chassis_controllable", 10);
    near_distance_ = declare_parameter<double>("near_distance", 0.5);
    folded_roll_threshold_rad_ = declare_parameter<double>(
                                     "tunnel_roll_threshold_deg", -80.0)
                                 * 3.14159265358979323846 / 180.0;
    roll_timeout_sec_ = declare_parameter<double>("roll_timeout_sec", 0.5);
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    base_frame_ = declare_parameter<std::string>("base_frame",
                                                 "base_footprint");
    const auto roll_topic = declare_parameter<std::string>(
        "roll_position_topic", "/serial/roll_position");
    roll_sub_ = create_subscription<std_msgs::msg::Float32>(
        roll_topic, rclcpp::QoS(10),
        [this](const std_msgs::msg::Float32::SharedPtr msg) {
          onRollPosition(msg);
        });
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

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
    chassis_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(50), [this]() { publishChassisState(); });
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

  void SemanticMap::onRollPosition(
      const std_msgs::msg::Float32::SharedPtr msg) {
    if (!std::isfinite(msg->data)) {
      roll_position_.reset();
      return;
    }
    roll_position_ = msg->data;
    last_roll_time_ = std::chrono::steady_clock::now();
  }

  void SemanticMap::publishChassisState() {
    // 底盘控制权只在这里判定。nav_command_node 只转发最终结果，
    // referee_bridge_node 只负责发布原始 roll。
    bool near = false;
    if (tf_buffer_) {
      try {
        const geometry_msgs::msg::TransformStamped tf =
            tf_buffer_->lookupTransform(map_frame_, base_frame_,
                                        tf2::TimePointZero,
                                        tf2::durationFromSec(0.05));
        const double x = tf.transform.translation.x;
        const double y = tf.transform.translation.y;
        near = geometry::regionDistance(region_, x, y) <= near_distance_;
      } catch (const tf2::TransformException&) {
        // 没有 map->base 定位时不主动接管底盘，保持上位机控制。
        near = false;
      }
    }

    const std::uint8_t controllable = geometry::chassisControllable(
        near, tunnelmode_, roll_position_.value_or(0.0),
        folded_roll_threshold_rad_);

    std_msgs::msg::Bool msg;
    msg.data = near;
    near_pub_->publish(msg);

    std_msgs::msg::UInt8 controllable_msg;
    controllable_msg.data = controllable;
    chassis_pub_->publish(controllable_msg);
  }

  void SemanticMap::publishTunnelmode() {
    // 走在路径上、前方 lookahead_ 米内会碰隧道就发 1。路径为空时发 2，
    // 下游据此保持直立，不会因为没收到规划就提前趴下。
    tunnelmode_ = next_morph_trigger(path_, lookahead_).has_value() ? 1 : 2;
    std_msgs::msg::UInt8 msg;
    msg.data = tunnelmode_;
    tunnelmode_pub_->publish(msg);
  }

}  // namespace guga_decision_common
