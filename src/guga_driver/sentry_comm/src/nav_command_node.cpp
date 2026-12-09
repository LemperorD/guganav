#include "sentry_comm/nav_command_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <thread>
#include <mutex>
#include <stdexcept>
#include <string>

namespace sentry_comm {

  namespace {

    constexpr int ASSEMBLY_PERIOD_MS = 20;

  }  // namespace

  NavCommandNode::NavCommandNode() : Node("sentry_comm_nav_command") {
    shm_name_ = declare_parameter<std::string>("shm_name", "/s2c_serial_comm");
    write_rate_hz_ = declare_parameter<double>("write_rate_hz", 100.0);
    command_timeout_sec_ = declare_parameter<double>("command_timeout_sec",
                                                     0.5);
    vel_trans_scale_ = declare_parameter<double>("vel_trans_scale", 40.0);
    vel_yaw_scale_ = declare_parameter<double>("vel_yaw_scale", 1.0);
    const std::string cmd_vel_topic = declare_parameter<std::string>(
        "cmd_vel_topic", "cmd_vel");
    const std::string odometry_topic = declare_parameter<std::string>(
        "odometry_topic", "odometry");
    const std::string pitch_mode_topic = declare_parameter<std::string>(
        "pitch_mode_topic", "/decision/pitch_mode");
    const std::string tunnel_mode_topic = declare_parameter<std::string>(
        "tunnel_mode_topic", "/semantic_map/tunnelmode");
    const std::string near_tunnel_topic = declare_parameter<std::string>(
        "near_tunnel_topic", "/semantic_map/near_tunnel");
    tunnel_roll_threshold_rad_ =
        declare_parameter<double>("tunnel_roll_threshold_deg", -80.0)
        * 3.14159265358979323846 / 180.0;

    if (!std::isfinite(command_timeout_sec_) || command_timeout_sec_ <= 0.0) {
      throw std::invalid_argument("command_timeout_sec 必须为有限正值");
    }

    NavCommandWriter::Config config;
    config.shm_name = shm_name_;
    config.write_rate_hz = write_rate_hz_;
    writer_ = std::make_unique<NavCommandWriter>(config);

    SnapshotReader::Config snapshot_config;
    snapshot_config.shm_name = shm_name_;
    snapshot_config.read_rate_hz = 100.0;
    snapshot_reader_ = std::make_unique<SnapshotReader>(snapshot_config);
    snapshot_reader_->start();


    cmd_vel_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
        cmd_vel_topic, rclcpp::QoS(10),
        [this](const geometry_msgs::msg::Twist::SharedPtr message) {
          onCmdVel(message);
        });
    pitch_mode_subscription_ = create_subscription<std_msgs::msg::UInt8>(
        pitch_mode_topic, rclcpp::QoS(10),
        [this](const std_msgs::msg::UInt8::SharedPtr message) {
          onPitchMode(message);
        });
    tunnel_mode_subscription_ = create_subscription<std_msgs::msg::UInt8>(
        tunnel_mode_topic, rclcpp::QoS(10),
        [this](const std_msgs::msg::UInt8::SharedPtr message) {
          onTunnelMode(message);
        });
    near_tunnel_subscription_ = create_subscription<std_msgs::msg::Bool>(
        near_tunnel_topic, rclcpp::QoS(10),
        [this](const std_msgs::msg::Bool::SharedPtr message) {
          std::lock_guard<std::mutex> lock(state_mutex_);
          near_tunnel_ = message->data;
        });
    odometry_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
        odometry_topic, rclcpp::QoS(10),
        [this](const nav_msgs::msg::Odometry::SharedPtr message) {
          onOdometry(message);
        });

    assembly_timer_ = create_wall_timer(
        std::chrono::milliseconds(ASSEMBLY_PERIOD_MS), [this] {
          assembleAndSubmit();
          logWriterHealth();
        });

    writer_->start();

    RCLCPP_INFO(get_logger(), "写入共享内存 %s（%.0f Hz），订阅 %s、%s、%s、%s",
                shm_name_.c_str(), write_rate_hz_, cmd_vel_topic.c_str(),
                odometry_topic.c_str(), pitch_mode_topic.c_str(),
                tunnel_mode_topic.c_str());
  }

  NavCommandNode::~NavCommandNode() {
    if (snapshot_reader_) {
      snapshot_reader_->stop();
    }
    if (writer_) {
      // 退出前补一帧安全值：速度清零、不变形、底盘控制权交回上位机(2)。
      // 否则服务端会把最后一帧（可能是 chassis_controllable=1）无限重发，
      // 电控持续处于全电控，上位机再也开不动底盘。
      s2c::serial_comm::NavWrite safe_write{};
      safe_write.serial.deform_chassis.chassis_controllable = 2;
      writer_->setCommand(safe_write);
      // 写入线程 100 Hz，留 ~50 ms 让它至少发一次。
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      writer_->stop();
    }
  }

  void NavCommandNode::onCmdVel(
      const geometry_msgs::msg::Twist::SharedPtr message) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    command_ = *message;
    has_command_ = true;
    last_command_time_ = std::chrono::steady_clock::now();
  }

  void NavCommandNode::onPitchMode(
      const std_msgs::msg::UInt8::SharedPtr message) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    // 当前按旧协议语义把过洞模式直接写入
    // deform_control，位定义由电控确认后再细分。
    pitch_mode_ = message->data;
  }

  void NavCommandNode::onTunnelMode(
      const std_msgs::msg::UInt8::SharedPtr message) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    tunnel_mode_ = message->data;
  }

  void NavCommandNode::onOdometry(
      const nav_msgs::msg::Odometry::SharedPtr message) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    position_.x = message->pose.pose.position.x;
    position_.y = message->pose.pose.position.y;
    position_.z = message->pose.pose.position.z;
    orientation_.w = message->pose.pose.orientation.w;
    orientation_.x = message->pose.pose.orientation.x;
    orientation_.y = message->pose.pose.orientation.y;
    orientation_.z = message->pose.pose.orientation.z;
    body_velocity_.x = message->twist.twist.linear.x;
    body_velocity_.y = message->twist.twist.linear.y;
    body_velocity_.z = message->twist.twist.linear.z;
    has_odometry_ = true;
  }

  void NavCommandNode::assembleAndSubmit() {
    s2c::serial_comm::NavWrite write{};
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      // 决策树的过洞指令与语义节点的隧道状态取按位或：任一置位就变形。
      // 这样决策树保留人工/规则兜底，机器人看到隧道也能自己趴下。
      write.serial.deform_chassis.deform_control = tunnel_mode_;

      // 底盘控制权：
      //   只有 tunnel_mode == 1（语义确认在隧道范围）且接近隧道、roll 还没
      //   倒下（> 阈值）时，才交给电控(1)；其余情况一律交回上位机(2)。
      //   约束：chassis_controllable == 1 时 tunnel_mode 必然为 1，也与
      //   deform_control == 1 同时成立，不会出现“电控接管底盘却没变形”。
      std::uint8_t chassis_controllable = 2;
      if (tunnel_mode_ != 0 && near_tunnel_ && snapshot_reader_) {
        s2c::serial_comm::AllInfo snapshot{};
        if (snapshot_reader_->latestSnapshot(snapshot)) {
          const bool deform_done =
              static_cast<double>(snapshot.mcu_data.roll_position)
              <= tunnel_roll_threshold_rad_;
          if (!deform_done) {
            chassis_controllable = 1;
          }
        }
      }
      write.serial.deform_chassis.chassis_controllable = chassis_controllable;

      const auto now = std::chrono::steady_clock::now();
      const bool is_fresh = has_command_
                            && now - last_command_time_
                                   <= std::chrono::duration<double>(
                                       command_timeout_sec_);
      if (is_fresh) {
        write.serial.deform_chassis.displacement_target_velocity_x =
            static_cast<float>(vel_trans_scale_ * command_.linear.x);
        write.serial.deform_chassis.displacement_target_velocity_y =
            static_cast<float>(vel_trans_scale_ * command_.linear.y);
        write.serial.deform_chassis.displacement_target_velocity_yaw =
            static_cast<float>(vel_yaw_scale_ * command_.angular.z);
      }

      if (has_odometry_) {
        write.nav_to_vision.current_position[0] = static_cast<float>(
            position_.x);
        write.nav_to_vision.current_position[1] = static_cast<float>(
            position_.y);
        write.nav_to_vision.current_position[2] = static_cast<float>(
            position_.z);
        const Vector3 world_velocity = rotate(orientation_, body_velocity_);
        write.nav_to_vision.current_velocity[0] = static_cast<float>(
            world_velocity.x);
        write.nav_to_vision.current_velocity[1] = static_cast<float>(
            world_velocity.y);
        write.nav_to_vision.current_velocity[2] = static_cast<float>(
            world_velocity.z);
        write.nav_to_vision.orientation_quaternion[0] = static_cast<float>(
            orientation_.w);
        write.nav_to_vision.orientation_quaternion[1] = static_cast<float>(
            orientation_.x);
        write.nav_to_vision.orientation_quaternion[2] = static_cast<float>(
            orientation_.y);
        write.nav_to_vision.orientation_quaternion[3] = static_cast<float>(
            orientation_.z);
      }
    }
    writer_->setCommand(write);
  }

  void NavCommandNode::logWriterHealth() {
    const NavCommandWriter::Stats stats = writer_->stats();
    if (stats.failures > last_failure_count_) {
      last_failure_count_ = stats.failures;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "写入共享内存失败，检查串口通信服务端与 shm_name");
    }
  }

  NavCommandNode::Vector3 NavCommandNode::rotate(const Quaternion& orientation,
                                                 const Vector3& vector) {
    const double tx = 2.0
                      * (orientation.y * vector.z - orientation.z * vector.y);
    const double ty = 2.0
                      * (orientation.z * vector.x - orientation.x * vector.z);
    const double tz = 2.0
                      * (orientation.x * vector.y - orientation.y * vector.x);
    return {vector.x + orientation.w * tx
                + (orientation.y * tz - orientation.z * ty),
            vector.y + orientation.w * ty
                + (orientation.z * tx - orientation.x * tz),
            vector.z + orientation.w * tz
                + (orientation.x * ty - orientation.y * tx)};
  }

}  // namespace sentry_comm

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<sentry_comm::NavCommandNode>();
    rclcpp::spin(node);
  } catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("sentry_comm_nav_command"), "启动失败: %s",
                 error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
