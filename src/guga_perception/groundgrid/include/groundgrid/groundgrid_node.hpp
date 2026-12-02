/*
 * Derived from dcmlr/groundgrid (BSD-3-Clause)
 * Copyright 2023 Dahlem Center for Machine Learning and Robotics, Freie
 * Universität Berlin Copyright 2026 guganav contributors
 */

#pragma once

#include "geometry.hpp"
#include "groundgrid/config.hpp"
#include "groundgrid/ground_segmentation.hpp"
#include "groundgrid/obstacle_grid_filter.hpp"
#include "groundgrid/rolling_grid_map.hpp"

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <chrono>
#include <deque>
#include <memory>
#include <vector>

namespace groundgrid {

  class GroundGridNode : public rclcpp::Node {
  public:
    explicit GroundGridNode(const rclcpp::NodeOptions& options);
    ~GroundGridNode() override = default;

    GroundGridNode(const GroundGridNode&) = delete;
    GroundGridNode& operator=(const GroundGridNode&) = delete;
    GroundGridNode(GroundGridNode&&) = delete;
    GroundGridNode& operator=(GroundGridNode&&) = delete;

    bool processOnce();

    bool processFrame(const pcl::PointCloud<pcl::PointXYZI>& cloud,
                      const guga_common::Point3d& lidar_position,
                      double timestamp_sec);

    [[nodiscard]] const pcl::PointCloud<pcl::PointXYZI>& obstacleCloud() const {
      return obstacle_cloud_;
    }
    [[nodiscard]] const pcl::PointCloud<pcl::PointXYZI>& rawObstacleCloud()
        const {
      return raw_obstacle_cloud_;
    }
    [[nodiscard]] const pcl::PointCloud<pcl::PointXYZI>& maskedWallCloud()
        const {
      return masked_wall_cloud_;
    }
    [[nodiscard]] const pcl::PointCloud<pcl::PointXYZI>& groundCloud() const {
      return ground_cloud_;
    }
    [[nodiscard]] const pcl::PointCloud<pcl::PointXYZI>& frameReturnCloud()
        const {
      return frame_return_cloud_;
    }
    [[nodiscard]] const RollingGridMap& gridMap() const {
      return grid_map_;
    }
    [[nodiscard]] const ObstacleGridFilter& obstacleFilter() const {
      return obstacle_filter_;
    }
    [[nodiscard]] bool isStaticWallMaskActive() const {
      return last_static_wall_mask_active_;
    }

  private:
    struct PendingScan {
      sensor_msgs::msg::PointCloud2::ConstSharedPtr msg;
      std::chrono::steady_clock::time_point received_at;
    };

    GroundGridConfig loadConfig();
    rcl_interfaces::msg::SetParametersResult onParametersSet(
        const std::vector<rclcpp::Parameter>& parameters);
    void onScanMessage(
        const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg);
    void onStaticMapMessage(
        const nav_msgs::msg::OccupancyGrid::ConstSharedPtr& msg);
    void onGicpStateMessage(const std_msgs::msg::UInt8::ConstSharedPtr& msg);
    [[nodiscard]] bool isGicpFine();
    [[nodiscard]] Transform2D lookupMapFromOdom() const;
    void drainPendingScans();
    void transformAndReceiveScan(
        const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg,
        const geometry_msgs::msg::TransformStamped* tf_msg);
    [[nodiscard]] rclcpp::Time outputStamp() const;
    void receiveFrame(const pcl::PointCloud<pcl::PointXYZI>& cloud,
                      const guga_common::Point3d& lidar_position,
                      float center_ground_z, double timestamp_sec);
    void buildDownsampledReturns(const pcl::PointCloud<pcl::PointXYZI>& frame,
                                 const guga_common::Point3d& lidar_position);
    [[nodiscard]] bool isInsideReceiveBand(double z_rel_lidar,
                                           double horizontal_dist) const;
    void publishOutputs();
    void publishCloud(
        const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& pub,
        const pcl::PointCloud<pcl::PointXYZI>& cloud);
    void publishSegmentedCloud();
    void publishElevationGrid();
    void publishElevationMesh();
    void publishSelfFilterBox();
    void publishObstacleGrid();

    GroundGridConfig config_;
    RollingGridMap grid_map_;
    GroundSegmentation segmentation_;
    ObstacleGridFilter obstacle_filter_;

    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    std::deque<PendingScan> pending_scans_;
    std::deque<pcl::PointCloud<pcl::PointXYZI>> frame_window_;
    pcl::PointCloud<pcl::PointXYZI> estimation_cloud_;
    pcl::PointCloud<pcl::PointXYZI> segmentation_cloud_;
    pcl::PointCloud<pcl::PointXYZI> raw_obstacle_cloud_;
    pcl::PointCloud<pcl::PointXYZI> obstacle_cloud_;
    pcl::PointCloud<pcl::PointXYZI> masked_wall_cloud_;
    pcl::PointCloud<pcl::PointXYZI> vis_obstacle_cloud_;
    pcl::PointCloud<pcl::PointXYZI> ground_cloud_;
    pcl::PointCloud<pcl::PointXYZI> frame_return_cloud_;

    guga_common::Point3d lidar_position_{};
    guga_common::Point3d pending_lidar_position_{};
    float pending_center_ground_z_{};
    double last_stamp_sec_{};
    rclcpp::Time last_stamp_ros_{0, 0, RCL_ROS_TIME};
    bool has_ros_stamp_{};
    bool has_pending_frame_{};
    bool has_published_vis_{};
    std::chrono::steady_clock::time_point last_vis_publish_time_{};

    uint8_t gicp_state_{};
    bool has_gicp_state_{};
    rclcpp::Time last_gicp_state_time_{0, 0, RCL_ROS_TIME};
    bool last_static_wall_mask_active_{};

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odometry_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_scan_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr
        sub_static_map_;
    rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr sub_gicp_state_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
        pub_terrain_map_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
        pub_terrain_returns_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
        pub_ground_cloud_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
        pub_segmented_cloud_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr
        pub_elevation_grid_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr
        pub_elevation_mesh_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
        pub_self_filter_box_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr
        pub_obstacle_grid_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
        pub_masked_wall_cloud_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
        param_callback_handle_;
    rclcpp::TimerBase::SharedPtr timer_;
  };

}  // namespace groundgrid
