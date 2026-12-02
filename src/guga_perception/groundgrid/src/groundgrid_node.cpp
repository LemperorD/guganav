/*
 * Derived from dcmlr/groundgrid (BSD-3-Clause)
 * Copyright 2023 Dahlem Center for Machine Learning and Robotics, Freie
 * Universität Berlin Copyright 2026 guganav contributors
 */

#include "groundgrid/groundgrid_node.hpp"

#include <Eigen/Geometry>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <limits>

namespace groundgrid {

  namespace {

    constexpr int TIMER_PERIOD_MS = 10;
    constexpr int SUB_QUEUE_DEPTH = 5;
    constexpr int PUB_QUEUE_DEPTH = 2;
    constexpr int RETURN_AZIMUTH_BINS = 720;
    constexpr size_t MAX_PENDING_SCANS = 20;
    constexpr double MIN_TF_WAIT_TIMEOUT_SEC = 0.05;
    constexpr int TF_WARN_THROTTLE_MS = 2000;
    constexpr double HALF_DIMENSION_SCALE = 0.5;
    constexpr double NANOSECONDS_PER_SECOND = 1.0e9;
    constexpr double TWO_PI = 2.0 * M_PI;
    constexpr float OCCUPANCY_CONFIDENCE_SCALE = 100.0f;
    constexpr int8_t MAX_OCCUPANCY_VALUE = 100;
    constexpr int8_t UNKNOWN_OCCUPANCY_VALUE = -1;
    constexpr int8_t FREE_OCCUPANCY_VALUE = 0;
    constexpr int8_t CANDIDATE_MAX_OCCUPANCY_VALUE = 80;
    constexpr float FREE_LOG_ODDS_DISPLAY_EPS = -0.01f;
    constexpr uint8_t GICP_STATE_FINE = 1;
    constexpr double MIN_GICP_TIMEOUT_SEC = 0.1;
    constexpr double CLOCK_BACKWARD_TOLERANCE_SEC = -0.5;
    constexpr uint8_t GROUND_RGB_R = 0;
    constexpr uint8_t GROUND_RGB_G = 230;
    constexpr uint8_t GROUND_RGB_B = 0;
    constexpr uint8_t OBSTACLE_RGB_R = 245;
    constexpr uint8_t OBSTACLE_RGB_G = 30;
    constexpr uint8_t OBSTACLE_RGB_B = 30;
    constexpr float MESH_MIN_CONFIDENCE = 0.01f;
    constexpr float MESH_MIN_ELEVATION_SPAN = 0.30f;
    constexpr float HILLSHADE_AMBIENT = 0.45f;
    constexpr float HILLSHADE_DIFFUSE = 0.55f;
    constexpr float MESH_ALPHA = 0.90f;
    constexpr float SELF_BOX_FILL_ALPHA = 0.22f;
    constexpr float SELF_BOX_EDGE_ALPHA = 0.90f;
    constexpr double SELF_BOX_EDGE_WIDTH = 0.012;
    constexpr double SELF_BOX_CENTER_DIAMETER = 0.04;
    constexpr double MIN_BOX_EXTENT = 1.0e-3;
    constexpr size_t VEC3_SIZE = 3;

    bool parseVec3(const std::vector<double>& vec, bool require_positive,
                   std::array<double, 3>& out) {
      if (vec.size() != VEC3_SIZE) {
        return false;
      }
      for (size_t i = 0; i < VEC3_SIZE; ++i) {
        if (!std::isfinite(vec[i])
            || (require_positive && vec[i] < MIN_BOX_EXTENT)) {
          return false;
        }
        out[i] = vec[i];
      }
      return true;
    }

    std_msgs::msg::ColorRGBA terrainTint(float t, float shade, float alpha) {
      struct ColorStop {
        float pos;
        float r;
        float g;
        float b;
      };
      constexpr ColorStop STOPS[] = {
          {0.00f, 0.24f, 0.56f, 0.28f},
          {0.35f, 0.58f, 0.72f, 0.36f},
          {0.70f, 0.82f, 0.76f, 0.58f},
          {1.00f, 0.95f, 0.94f, 0.90f},
      };
      const float clamped = std::clamp(t, 0.0f, 1.0f);
      std_msgs::msg::ColorRGBA color;
      color.a = alpha;
      for (size_t idx = 0; idx + 1 < std::size(STOPS); ++idx) {
        if (clamped <= STOPS[idx + 1].pos) {
          const float ratio = (clamped - STOPS[idx].pos)
                              / (STOPS[idx + 1].pos - STOPS[idx].pos);
          color.r = (STOPS[idx].r + ratio * (STOPS[idx + 1].r - STOPS[idx].r))
                    * shade;
          color.g = (STOPS[idx].g + ratio * (STOPS[idx + 1].g - STOPS[idx].g))
                    * shade;
          color.b = (STOPS[idx].b + ratio * (STOPS[idx + 1].b - STOPS[idx].b))
                    * shade;
          return color;
        }
      }
      color.r = STOPS[std::size(STOPS) - 1].r * shade;
      color.g = STOPS[std::size(STOPS) - 1].g * shade;
      color.b = STOPS[std::size(STOPS) - 1].b * shade;
      return color;
    }

    float computeTriangleShade(const geometry_msgs::msg::Point& p0,
                               const geometry_msgs::msg::Point& p1,
                               const geometry_msgs::msg::Point& p2) {
      const double ux = p1.x - p0.x;
      const double uy = p1.y - p0.y;
      const double uz = p1.z - p0.z;
      const double vx = p2.x - p0.x;
      const double vy = p2.y - p0.y;
      const double vz = p2.z - p0.z;

      double nx = uy * vz - uz * vy;
      double ny = uz * vx - ux * vz;
      double nz = ux * vy - uy * vx;
      if (nz < 0.0) {
        nx = -nx;
        ny = -ny;
        nz = -nz;
      }
      const double norm = std::sqrt(nx * nx + ny * ny + nz * nz);
      if (norm <= 1.0e-9) {
        return 1.0f;
      }
      constexpr double LIGHT_X = 0.40;
      constexpr double LIGHT_Y = 0.50;
      constexpr double LIGHT_Z = 0.7681145748;
      const double dot = std::clamp(
          (nx * LIGHT_X + ny * LIGHT_Y + nz * LIGHT_Z) / norm, 0.0, 1.0);
      return HILLSHADE_AMBIENT + HILLSHADE_DIFFUSE * static_cast<float>(dot);
    }

    double extractYawFromQuaternion(const geometry_msgs::msg::Quaternion& q) {
      const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
      const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
      return std::atan2(siny_cosp, cosy_cosp);
    }

    rclcpp::SubscriptionOptions makeTfSubOptions() {
      rclcpp::SubscriptionOptions opts;
      // /tf_static and /map use TRANSIENT_LOCAL durability, which rclcpp
      // forbids with intra-process comms enabled on the parent ComposableNode.
      opts.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
      return opts;
    }

  }  // namespace

  GroundGridConfig GroundGridNode::loadConfig() {
    GroundGridConfig config{};
    config.scan_topic = declare_parameter("scan_topic", config.scan_topic);
    config.map_frame = declare_parameter("map_frame", config.map_frame);
    config.odom_frame = declare_parameter("odom_frame", config.odom_frame);
    config.base_frame = declare_parameter("base_frame", config.base_frame);
    config.self_filter_frame = declare_parameter("self_filter_frame",
                                                 config.self_filter_frame);
    config.static_map_topic = declare_parameter("static_map_topic",
                                                config.static_map_topic);
    config.gicp_state_topic = declare_parameter("gicp_state_topic",
                                                config.gicp_state_topic);

    config.dimension = declare_parameter("dimension", config.dimension);
    config.resolution = declare_parameter("resolution", config.resolution);

    config.accumulate_frames = static_cast<int>(
        declare_parameter("accumulate_frames", config.accumulate_frames));
    config.obstacle_frames = static_cast<int>(
        declare_parameter("obstacle_frames", config.obstacle_frames));
    config.point_stride = static_cast<int>(
        declare_parameter("point_stride", config.point_stride));

    config.self_filter_radius = std::max(
        declare_parameter("self_filter_radius", config.self_filter_radius),
        0.0);
    config.self_filter_box_enable = declare_parameter(
        "self_filter_box_enable", config.self_filter_box_enable);
    const auto box_center = declare_parameter<std::vector<double>>(
        "self_filter_box_center",
        std::vector<double>(config.self_filter_box_center.begin(),
                            config.self_filter_box_center.end()));
    if (!parseVec3(box_center, false, config.self_filter_box_center)) {
      RCLCPP_WARN(get_logger(),
                  "Invalid self_filter_box_center (need 3 finite values), "
                  "keeping default [%.3f, %.3f, %.3f]",
                  config.self_filter_box_center[0],
                  config.self_filter_box_center[1],
                  config.self_filter_box_center[2]);
    }
    const auto box_size = declare_parameter<std::vector<double>>(
        "self_filter_box_size",
        std::vector<double>(config.self_filter_box_size.begin(),
                            config.self_filter_box_size.end()));
    if (!parseVec3(box_size, true, config.self_filter_box_size)) {
      RCLCPP_WARN(get_logger(),
                  "Invalid self_filter_box_size (need 3 positive values), "
                  "keeping default [%.3f, %.3f, %.3f]",
                  config.self_filter_box_size[0],
                  config.self_filter_box_size[1],
                  config.self_filter_box_size[2]);
    }
    config.lidar_height_above_ground = declare_parameter(
        "lidar_height_above_ground", config.lidar_height_above_ground);
    config.min_relative_z = declare_parameter("min_relative_z",
                                              config.min_relative_z);
    config.max_relative_z = declare_parameter("max_relative_z",
                                              config.max_relative_z);
    config.distance_ratio_z = declare_parameter("distance_ratio_z",
                                                config.distance_ratio_z);

    config.min_distance = declare_parameter("min_distance",
                                            config.min_distance);
    config.patch_size_change_distance = declare_parameter(
        "patch_size_change_distance", config.patch_size_change_distance);
    config.vertical_point_ang_dist = declare_parameter(
        "vertical_point_ang_dist", config.vertical_point_ang_dist);
    config.expected_points_scale = declare_parameter(
        "expected_points_scale", config.expected_points_scale);

    config.point_count_cell_variance_threshold = static_cast<int>(
        declare_parameter("point_count_cell_variance_threshold",
                          config.point_count_cell_variance_threshold));
    config.distance_factor = declare_parameter("distance_factor",
                                               config.distance_factor);
    config.minimum_distance_factor = declare_parameter(
        "minimum_distance_factor", config.minimum_distance_factor);
    config.ground_patch_detection_minimum_point_count_threshold =
        declare_parameter(
            "ground_patch_detection_minimum_point_count_threshold",
            config.ground_patch_detection_minimum_point_count_threshold);
    config.occupied_cells_point_count_factor = declare_parameter(
        "occupied_cells_point_count_factor",
        config.occupied_cells_point_count_factor);
    config.occupied_cells_decrease_factor = declare_parameter(
        "occupied_cells_decrease_factor",
        config.occupied_cells_decrease_factor);

    config.outlier_tolerance = declare_parameter("outlier_tolerance",
                                                 config.outlier_tolerance);
    config.min_outlier_detection_ground_confidence = declare_parameter(
        "min_outlier_detection_ground_confidence",
        config.min_outlier_detection_ground_confidence);

    config.min_point_height_threshold = declare_parameter(
        "min_point_height_threshold", config.min_point_height_threshold);
    config.min_point_height_obstacle_threshold = declare_parameter(
        "min_point_height_obstacle_threshold",
        config.min_point_height_obstacle_threshold);
    config.ceiling_clearance = declare_parameter("ceiling_clearance",
                                                 config.ceiling_clearance);
    config.vis_max_obstacle_height = declare_parameter(
        "vis_max_obstacle_height", config.vis_max_obstacle_height);
    config.vis_publish_rate_hz = std::max(
        declare_parameter("vis_publish_rate_hz", config.vis_publish_rate_hz),
        0.0);
    config.tf_wait_timeout_sec = std::max(
        declare_parameter("tf_wait_timeout_sec", config.tf_wait_timeout_sec),
        MIN_TF_WAIT_TIMEOUT_SEC);
    config.is_drop_considered = declare_parameter("consider_drop",
                                                  config.is_drop_considered);
    config.scan_qos_best_effort = declare_parameter(
        "scan_qos_best_effort", config.scan_qos_best_effort);

    auto& filt = config.obstacle_filter;
    filt.log_odds_enable = declare_parameter("obstacle_filter_log_odds_enable",
                                             filt.log_odds_enable);
    filt.static_wall_mask_enable = declare_parameter(
        "obstacle_filter_static_wall_mask_enable",
        filt.static_wall_mask_enable);
    filt.dimension = declare_parameter("obstacle_filter_dimension",
                                       filt.dimension);
    filt.resolution = declare_parameter("obstacle_filter_resolution",
                                        filt.resolution);
    filt.log_odds_hit = static_cast<float>(
        declare_parameter("obstacle_filter_log_odds_hit",
                          static_cast<double>(filt.log_odds_hit)));
    filt.log_odds_miss = static_cast<float>(
        declare_parameter("obstacle_filter_log_odds_miss",
                          static_cast<double>(filt.log_odds_miss)));
    filt.log_odds_min = static_cast<float>(
        declare_parameter("obstacle_filter_log_odds_min",
                          static_cast<double>(filt.log_odds_min)));
    filt.log_odds_max = static_cast<float>(
        declare_parameter("obstacle_filter_log_odds_max",
                          static_cast<double>(filt.log_odds_max)));
    filt.log_odds_occ_threshold = static_cast<float>(
        declare_parameter("obstacle_filter_log_odds_occ_threshold",
                          static_cast<double>(filt.log_odds_occ_threshold)));
    filt.log_odds_free_threshold = static_cast<float>(
        declare_parameter("obstacle_filter_log_odds_free_threshold",
                          static_cast<double>(filt.log_odds_free_threshold)));
    filt.raytrace_max_range = declare_parameter(
        "obstacle_filter_raytrace_max_range", filt.raytrace_max_range);
    filt.raytrace_endpoint_margin = declare_parameter(
        "obstacle_filter_raytrace_endpoint_margin",
        filt.raytrace_endpoint_margin);
    filt.protect_hit_neighbors = declare_parameter(
        "obstacle_filter_protect_hit_neighbors", filt.protect_hit_neighbors);
    filt.static_wall_band_m = std::max(
        declare_parameter("obstacle_filter_static_wall_band_m",
                          filt.static_wall_band_m),
        0.0);
    filt.static_map_occupied_threshold = static_cast<int>(
        declare_parameter("obstacle_filter_static_map_occupied_threshold",
                          filt.static_map_occupied_threshold));
    config.obstacle_filter_require_gicp_fine = declare_parameter(
        "obstacle_filter_require_gicp_fine",
        config.obstacle_filter_require_gicp_fine);
    config.obstacle_filter_gicp_state_timeout_sec = std::max(
        declare_parameter("obstacle_filter_gicp_state_timeout_sec",
                          config.obstacle_filter_gicp_state_timeout_sec),
        MIN_GICP_TIMEOUT_SEC);

    config.accumulate_frames = std::max(config.accumulate_frames, 1);
    config.obstacle_frames = std::clamp(config.obstacle_frames, 1,
                                        config.accumulate_frames);
    config.point_stride = std::max(config.point_stride, 1);
    return config;
  }

  GroundGridNode::GroundGridNode(const rclcpp::NodeOptions& options)
      : Node("groundgrid", options),
        config_(loadConfig()),
        grid_map_(config_.dimension, config_.resolution),
        segmentation_(config_),
        obstacle_filter_(config_.obstacle_filter),
        tf_buffer_(std::make_unique<tf2_ros::Buffer>(get_clock())),
        tf_listener_(std::make_shared<tf2_ros::TransformListener>(
            *tf_buffer_, this, false, tf2_ros::DynamicListenerQoS(),
            tf2_ros::StaticListenerQoS(), makeTfSubOptions(),
            makeTfSubOptions())) {
    segmentation_.init(grid_map_.size(), grid_map_.resolution());

    RCLCPP_INFO(
        get_logger(),
        "GroundGrid initialized: scan_topic='%s' (qos=%s), %dx%d cells "
        "(%.2f m @ %.3f m), accum=%d/%d frames, stride=%d, "
        "height_tol=[%.3f, %.3f] m, ceiling=%.3f m, tf_wait=%.2f s, "
        "self_box=%s (frame='%s', center=[%.2f, %.2f, %.2f], "
        "size=[%.2f, %.2f, %.2f]), obs_filter(log_odds=%s %.2fm@%.3fm, "
        "wall_mask=%s band=%.3fm require_gicp=%s)",
        config_.scan_topic.c_str(),
        config_.scan_qos_best_effort ? "best_effort" : "reliable",
        grid_map_.size(), grid_map_.size(),
        static_cast<double>(grid_map_.size()) * grid_map_.resolution(),
        grid_map_.resolution(), config_.accumulate_frames,
        config_.obstacle_frames, config_.point_stride,
        config_.min_point_height_obstacle_threshold,
        config_.min_point_height_threshold, config_.ceiling_clearance,
        config_.tf_wait_timeout_sec,
        config_.self_filter_box_enable ? "on" : "off",
        config_.self_filter_frame.c_str(), config_.self_filter_box_center[0],
        config_.self_filter_box_center[1], config_.self_filter_box_center[2],
        config_.self_filter_box_size[0], config_.self_filter_box_size[1],
        config_.self_filter_box_size[2],
        config_.obstacle_filter.log_odds_enable ? "on" : "off",
        config_.obstacle_filter.dimension, config_.obstacle_filter.resolution,
        config_.obstacle_filter.static_wall_mask_enable ? "on" : "off",
        config_.obstacle_filter.static_wall_band_m,
        config_.obstacle_filter_require_gicp_fine ? "on" : "off");

    sub_odometry_ = create_subscription<nav_msgs::msg::Odometry>(
        "lidar_odometry", SUB_QUEUE_DEPTH,
        [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
          const auto& position = msg->pose.pose.position;
          lidar_position_.x = position.x;
          lidar_position_.y = position.y;
          lidar_position_.z = position.z;
        });

    const auto scan_qos = config_.scan_qos_best_effort
                              ? rclcpp::SensorDataQoS().keep_last(
                                  SUB_QUEUE_DEPTH)
                              : rclcpp::QoS(SUB_QUEUE_DEPTH).reliable();
    sub_scan_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        config_.scan_topic, scan_qos,
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
          onScanMessage(msg);
        });

    sub_static_map_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        config_.static_map_topic, rclcpp::QoS(1).reliable().transient_local(),
        [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
          onStaticMapMessage(msg);
        },
        makeTfSubOptions());

    sub_gicp_state_ = create_subscription<std_msgs::msg::UInt8>(
        config_.gicp_state_topic, rclcpp::QoS(SUB_QUEUE_DEPTH).reliable(),
        [this](std_msgs::msg::UInt8::ConstSharedPtr msg) {
          onGicpStateMessage(msg);
        });

    pub_terrain_map_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "terrain_map", PUB_QUEUE_DEPTH);
    pub_terrain_returns_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "terrain_returns_current", PUB_QUEUE_DEPTH);
    pub_ground_cloud_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "groundgrid/ground_cloud", PUB_QUEUE_DEPTH);
    pub_segmented_cloud_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "groundgrid/segmented_cloud", PUB_QUEUE_DEPTH);
    pub_elevation_grid_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
        "groundgrid/elevation_grid", PUB_QUEUE_DEPTH);
    pub_elevation_mesh_ = create_publisher<visualization_msgs::msg::Marker>(
        "groundgrid/elevation_mesh", PUB_QUEUE_DEPTH);
    pub_self_filter_box_ =
        create_publisher<visualization_msgs::msg::MarkerArray>(
            "groundgrid/self_filter_box", PUB_QUEUE_DEPTH);
    pub_obstacle_grid_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
        "groundgrid/obstacle_grid", PUB_QUEUE_DEPTH);
    pub_masked_wall_cloud_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "groundgrid/masked_wall_cloud", PUB_QUEUE_DEPTH);

    param_callback_handle_ = add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& parameters) {
          return onParametersSet(parameters);
        });

    timer_ = create_wall_timer(std::chrono::milliseconds(TIMER_PERIOD_MS),
                               [this]() { processOnce(); });
  }

  rcl_interfaces::msg::SetParametersResult GroundGridNode::onParametersSet(
      const std::vector<rclcpp::Parameter>& parameters) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    GroundGridConfig next = config_;
    bool box_updated = false;
    bool seg_updated = false;
    bool filter_updated = false;
    for (const auto& param : parameters) {
      const std::string& name = param.get_name();
      if (name == "self_filter_box_enable") {
        next.self_filter_box_enable = param.as_bool();
        box_updated = true;
      } else if (name == "self_filter_frame") {
        next.self_filter_frame = param.as_string();
        box_updated = true;
      } else if (name == "self_filter_box_center") {
        if (!parseVec3(param.as_double_array(), false,
                       next.self_filter_box_center)) {
          result.successful = false;
          result.reason = "self_filter_box_center requires 3 finite doubles";
          return result;
        }
        box_updated = true;
      } else if (name == "self_filter_box_size") {
        if (!parseVec3(param.as_double_array(), true,
                       next.self_filter_box_size)) {
          result.successful = false;
          result.reason = "self_filter_box_size requires 3 positive doubles";
          return result;
        }
        box_updated = true;
      } else if (name == "self_filter_radius") {
        const double val = param.as_double();
        if (!std::isfinite(val) || val < 0.0) {
          result.successful = false;
          result.reason = "self_filter_radius must be finite and >= 0";
          return result;
        }
        next.self_filter_radius = val;
      } else if (name == "ceiling_clearance") {
        const double val = param.as_double();
        if (!std::isfinite(val) || val <= 0.0) {
          result.successful = false;
          result.reason = "ceiling_clearance must be finite and > 0";
          return result;
        }
        next.ceiling_clearance = val;
        seg_updated = true;
      } else if (name == "obstacle_filter_log_odds_enable") {
        next.obstacle_filter.log_odds_enable = param.as_bool();
        filter_updated = true;
      } else if (name == "obstacle_filter_static_wall_mask_enable") {
        next.obstacle_filter.static_wall_mask_enable = param.as_bool();
        filter_updated = true;
      } else if (name == "obstacle_filter_static_wall_band_m") {
        const double val = param.as_double();
        if (!std::isfinite(val) || val < 0.0) {
          result.successful = false;
          result.reason =
              "obstacle_filter_static_wall_band_m must be finite and >= 0";
          return result;
        }
        next.obstacle_filter.static_wall_band_m = val;
        filter_updated = true;
      } else if (name == "obstacle_filter_static_map_occupied_threshold") {
        const int val = static_cast<int>(param.as_int());
        if (val < 1 || val > 100) {
          result.successful = false;
          result.reason =
              "obstacle_filter_static_map_occupied_threshold must be in [1, "
              "100]";
          return result;
        }
        next.obstacle_filter.static_map_occupied_threshold = val;
        filter_updated = true;
      } else if (name == "obstacle_filter_log_odds_hit") {
        const double val = param.as_double();
        if (!std::isfinite(val) || val <= 0.0) {
          result.successful = false;
          result.reason = "obstacle_filter_log_odds_hit must be positive";
          return result;
        }
        next.obstacle_filter.log_odds_hit = static_cast<float>(val);
        filter_updated = true;
      } else if (name == "obstacle_filter_log_odds_miss") {
        const double val = param.as_double();
        if (!std::isfinite(val) || val <= 0.0) {
          result.successful = false;
          result.reason = "obstacle_filter_log_odds_miss must be positive";
          return result;
        }
        next.obstacle_filter.log_odds_miss = static_cast<float>(val);
        filter_updated = true;
      } else if (name == "obstacle_filter_log_odds_occ_threshold") {
        const double val = param.as_double();
        if (!std::isfinite(val)) {
          result.successful = false;
          result.reason =
              "obstacle_filter_log_odds_occ_threshold must be finite";
          return result;
        }
        next.obstacle_filter.log_odds_occ_threshold = static_cast<float>(val);
        filter_updated = true;
      } else if (name == "obstacle_filter_log_odds_free_threshold") {
        const double val = param.as_double();
        if (!std::isfinite(val)) {
          result.successful = false;
          result.reason =
              "obstacle_filter_log_odds_free_threshold must be finite";
          return result;
        }
        next.obstacle_filter.log_odds_free_threshold = static_cast<float>(val);
        filter_updated = true;
      } else if (name == "obstacle_filter_raytrace_max_range") {
        const double val = param.as_double();
        if (!std::isfinite(val) || val < 0.0) {
          result.successful = false;
          result.reason =
              "obstacle_filter_raytrace_max_range must be finite and >= 0";
          return result;
        }
        next.obstacle_filter.raytrace_max_range = val;
        filter_updated = true;
      } else if (name == "obstacle_filter_raytrace_endpoint_margin") {
        const double val = param.as_double();
        if (!std::isfinite(val) || val < 0.0) {
          result.successful = false;
          result.reason =
              "obstacle_filter_raytrace_endpoint_margin must be finite and >= "
              "0";
          return result;
        }
        next.obstacle_filter.raytrace_endpoint_margin = val;
        filter_updated = true;
      } else if (name == "obstacle_filter_protect_hit_neighbors") {
        next.obstacle_filter.protect_hit_neighbors = param.as_bool();
        filter_updated = true;
      } else if (name == "obstacle_filter_require_gicp_fine") {
        next.obstacle_filter_require_gicp_fine = param.as_bool();
      } else if (name == "obstacle_filter_gicp_state_timeout_sec") {
        const double val = param.as_double();
        if (!std::isfinite(val) || val < MIN_GICP_TIMEOUT_SEC) {
          result.successful = false;
          result.reason =
              "obstacle_filter_gicp_state_timeout_sec must be >= 0.1";
          return result;
        }
        next.obstacle_filter_gicp_state_timeout_sec = val;
      }
    }

    config_ = next;
    if (seg_updated) {
      segmentation_.updateConfig(config_);
    }
    if (filter_updated) {
      obstacle_filter_.updateParameters(config_.obstacle_filter);
    }
    if (box_updated && pub_self_filter_box_->get_subscription_count() > 0) {
      publishSelfFilterBox();
    }
    return result;
  }

  void GroundGridNode::onStaticMapMessage(
      const nav_msgs::msg::OccupancyGrid::ConstSharedPtr& msg) {
    const double origin_yaw = extractYawFromQuaternion(
        msg->info.origin.orientation);
    obstacle_filter_.setStaticMap(
        msg->info.width, msg->info.height,
        static_cast<double>(msg->info.resolution), msg->info.origin.position.x,
        msg->info.origin.position.y, origin_yaw, msg->data);
    RCLCPP_INFO(get_logger(),
                "ObstacleGridFilter received static map '%s': %ux%u @ %.3f m, "
                "origin=(%.2f, %.2f, yaw=%.3f), wall_band=%.3f m",
                config_.static_map_topic.c_str(), msg->info.width,
                msg->info.height, msg->info.resolution,
                msg->info.origin.position.x, msg->info.origin.position.y,
                origin_yaw, config_.obstacle_filter.static_wall_band_m);
  }

  void GroundGridNode::onGicpStateMessage(
      const std_msgs::msg::UInt8::ConstSharedPtr& msg) {
    gicp_state_ = msg->data;
    has_gicp_state_ = true;
    last_gicp_state_time_ = get_clock()->now();
  }

  bool GroundGridNode::isGicpFine() {
    if (!config_.obstacle_filter_require_gicp_fine) {
      return true;
    }
    if (!has_gicp_state_ || gicp_state_ != GICP_STATE_FINE) {
      return false;
    }
    const double age_sec =
        (get_clock()->now() - last_gicp_state_time_).seconds();
    return age_sec >= CLOCK_BACKWARD_TOLERANCE_SEC
           && age_sec <= config_.obstacle_filter_gicp_state_timeout_sec;
  }

  Transform2D GroundGridNode::lookupMapFromOdom() const {
    Transform2D result{};
    if (config_.map_frame.empty() || config_.odom_frame.empty()) {
      return result;
    }
    geometry_msgs::msg::TransformStamped tf_msg;
    bool ok = false;
    if (has_ros_stamp_) {
      try {
        tf_msg = tf_buffer_->lookupTransform(config_.map_frame,
                                             config_.odom_frame,
                                             tf2_ros::fromMsg(last_stamp_ros_));
        ok = true;
      } catch (const tf2::TransformException&) {
      }
    }
    if (!ok) {
      try {
        tf_msg = tf_buffer_->lookupTransform(
            config_.map_frame, config_.odom_frame, tf2::TimePointZero);
        ok = true;
      } catch (const tf2::TransformException&) {
        return result;
      }
    }

    const double yaw = extractYawFromQuaternion(tf_msg.transform.rotation);
    result.tx = tf_msg.transform.translation.x;
    result.ty = tf_msg.transform.translation.y;
    result.cos_yaw = std::cos(yaw);
    result.sin_yaw = std::sin(yaw);
    result.is_valid = std::isfinite(result.tx) && std::isfinite(result.ty)
                      && std::isfinite(result.cos_yaw)
                      && std::isfinite(result.sin_yaw);
    return result;
  }

  void GroundGridNode::onScanMessage(
      const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg) {
    const std::string& cloud_frame = msg->header.frame_id;
    const bool is_in_odom = cloud_frame.empty()
                            || cloud_frame == config_.odom_frame;
    if (is_in_odom) {
      transformAndReceiveScan(msg, nullptr);
      return;
    }

    pending_scans_.push_back(
        PendingScan{msg, std::chrono::steady_clock::now()});
    while (pending_scans_.size() > MAX_PENDING_SCANS) {
      pending_scans_.pop_front();
    }
    drainPendingScans();
  }

  void GroundGridNode::drainPendingScans() {
    if (pending_scans_.empty()) {
      return;
    }

    const auto now_wall = std::chrono::steady_clock::now();
    std::vector<sensor_msgs::msg::PointCloud2::ConstSharedPtr> ready_scans;

    while (!pending_scans_.empty()) {
      const auto& item = pending_scans_.front();
      const std::string& cloud_frame = item.msg->header.frame_id;
      const tf2::TimePoint scan_time = tf2_ros::fromMsg(item.msg->header.stamp);
      std::string err_str;

      // Exact-timestamp BufferCore check: wait for LIO TF to catch up to the
      // scan stamp instead of transforming with a stale TimePointZero pose,
      // which twists walls during fast spinning (littleTES).
      if (tf_buffer_->canTransform(config_.odom_frame, cloud_frame, scan_time,
                                   &err_str)) {
        ready_scans.push_back(item.msg);
        pending_scans_.pop_front();
        continue;
      }

      const double wait_sec =
          std::chrono::duration<double>(now_wall - item.received_at).count();
      const bool expired_past = err_str.find("into the past")
                                != std::string::npos;
      if (expired_past || wait_sec > config_.tf_wait_timeout_sec) {
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), TF_WARN_THROTTLE_MS,
            "Drop scan waiting for TF %s -> %s (wait=%.3f s): %s",
            config_.odom_frame.c_str(), cloud_frame.c_str(), wait_sec,
            err_str.c_str());
        pending_scans_.pop_front();
        continue;
      }

      // Scan stamp is still in the future of TF; newer queued scans are too.
      break;
    }

    if (ready_scans.empty()) {
      return;
    }

    const size_t keep_count = std::min(
        ready_scans.size(), static_cast<size_t>(config_.accumulate_frames));
    const size_t start_idx = ready_scans.size() - keep_count;
    for (size_t idx = start_idx; idx < ready_scans.size(); ++idx) {
      const auto& scan_msg = ready_scans[idx];
      try {
        const auto tf_msg = tf_buffer_->lookupTransform(
            config_.odom_frame, scan_msg->header.frame_id,
            tf2_ros::fromMsg(scan_msg->header.stamp));
        transformAndReceiveScan(scan_msg, &tf_msg);
      } catch (const tf2::TransformException& ex) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), TF_WARN_THROTTLE_MS,
                             "TF %s -> %s lookup failed after canTransform: %s",
                             config_.odom_frame.c_str(),
                             scan_msg->header.frame_id.c_str(), ex.what());
      }
    }
  }

  void GroundGridNode::transformAndReceiveScan(
      const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg,
      const geometry_msgs::msg::TransformStamped* tf_msg) {
    const rclcpp::Time ros_stamp(msg->header.stamp);
    const double stamp_sec = ros_stamp.seconds();
    const bool is_in_odom = (tf_msg == nullptr);

    guga_common::Point3d sensor_origin = lidar_position_;
    Eigen::Matrix3f rot = Eigen::Matrix3f::Identity();
    Eigen::Vector3f trans = Eigen::Vector3f::Zero();

    if (!is_in_odom) {
      const auto& t = tf_msg->transform.translation;
      const auto& q = tf_msg->transform.rotation;
      sensor_origin.x = t.x;
      sensor_origin.y = t.y;
      sensor_origin.z = t.z;

      Eigen::Quaternionf quat(static_cast<float>(q.w), static_cast<float>(q.x),
                              static_cast<float>(q.y), static_cast<float>(q.z));
      rot = quat.normalized().toRotationMatrix();
      trans = Eigen::Vector3f(static_cast<float>(t.x), static_cast<float>(t.y),
                              static_cast<float>(t.z));
    }

    float center_ground_z = static_cast<float>(
        sensor_origin.z - config_.lidar_height_above_ground);
    if (!config_.base_frame.empty()) {
      try {
        const auto base_tf = tf_buffer_->lookupTransform(
            config_.odom_frame, config_.base_frame,
            tf2_ros::fromMsg(msg->header.stamp));
        center_ground_z = static_cast<float>(base_tf.transform.translation.z);
      } catch (const tf2::TransformException&) {
        try {
          const auto base_tf = tf_buffer_->lookupTransform(
              config_.odom_frame, config_.base_frame, tf2::TimePointZero);
          center_ground_z = static_cast<float>(base_tf.transform.translation.z);
        } catch (const tf2::TransformException&) {
        }
      }
    }

    const size_t total_pts = static_cast<size_t>(msg->width)
                             * static_cast<size_t>(msg->height);
    const double max_radius = config_.dimension * HALF_DIMENSION_SCALE;
    const double max_radius_sq = max_radius * max_radius;
    const double self_radius_sq = config_.self_filter_radius
                                  * config_.self_filter_radius;
    const int stride = config_.point_stride;

    bool use_box_filter = false;
    Eigen::Matrix3f sf_rot = Eigen::Matrix3f::Identity();
    Eigen::Vector3f sf_trans = Eigen::Vector3f::Zero();
    float box_min_x{};
    float box_max_x{};
    float box_min_y{};
    float box_max_y{};
    float box_min_z{};
    float box_max_z{};

    if (config_.self_filter_box_enable && !config_.self_filter_frame.empty()) {
      const std::string source_frame = is_in_odom ? config_.odom_frame
                                                  : msg->header.frame_id;
      geometry_msgs::msg::TransformStamped sf_tf;
      try {
        sf_tf = tf_buffer_->lookupTransform(
            config_.self_filter_frame, source_frame,
            tf2_ros::fromMsg(msg->header.stamp));
        use_box_filter = true;
      } catch (const tf2::TransformException&) {
        try {
          sf_tf = tf_buffer_->lookupTransform(config_.self_filter_frame,
                                              source_frame, tf2::TimePointZero);
          use_box_filter = true;
        } catch (const tf2::TransformException& ex) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), TF_WARN_THROTTLE_MS,
                               "Self-filter TF %s -> %s unavailable: %s",
                               config_.self_filter_frame.c_str(),
                               source_frame.c_str(), ex.what());
        }
      }

      if (use_box_filter) {
        const auto& st = sf_tf.transform.translation;
        const auto& sq = sf_tf.transform.rotation;
        Eigen::Quaternionf sf_quat(
            static_cast<float>(sq.w), static_cast<float>(sq.x),
            static_cast<float>(sq.y), static_cast<float>(sq.z));
        sf_rot = sf_quat.normalized().toRotationMatrix();
        sf_trans = Eigen::Vector3f(static_cast<float>(st.x),
                                   static_cast<float>(st.y),
                                   static_cast<float>(st.z));
        const double half_x = config_.self_filter_box_size[0]
                              * HALF_DIMENSION_SCALE;
        const double half_y = config_.self_filter_box_size[1]
                              * HALF_DIMENSION_SCALE;
        const double half_z = config_.self_filter_box_size[2]
                              * HALF_DIMENSION_SCALE;
        box_min_x = static_cast<float>(config_.self_filter_box_center[0]
                                       - half_x);
        box_max_x = static_cast<float>(config_.self_filter_box_center[0]
                                       + half_x);
        box_min_y = static_cast<float>(config_.self_filter_box_center[1]
                                       - half_y);
        box_max_y = static_cast<float>(config_.self_filter_box_center[1]
                                       + half_y);
        box_min_z = static_cast<float>(config_.self_filter_box_center[2]
                                       - half_z);
        box_max_z = static_cast<float>(config_.self_filter_box_center[2]
                                       + half_z);
      }
    }

    pcl::PointCloud<pcl::PointXYZI> odom_cloud;
    odom_cloud.reserve(total_pts / static_cast<size_t>(stride) + 1);

    sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");

    size_t idx{};
    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z, ++idx) {
      if (stride > 1 && (idx % static_cast<size_t>(stride) != 0)) {
        continue;
      }

      const float px = *iter_x;
      const float py = *iter_y;
      const float pz = *iter_z;
      if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz)) {
        continue;
      }

      if (use_box_filter) {
        const float bx = sf_rot(0, 0) * px + sf_rot(0, 1) * py
                         + sf_rot(0, 2) * pz + sf_trans.x();
        const float by = sf_rot(1, 0) * px + sf_rot(1, 1) * py
                         + sf_rot(1, 2) * pz + sf_trans.y();
        const float bz = sf_rot(2, 0) * px + sf_rot(2, 1) * py
                         + sf_rot(2, 2) * pz + sf_trans.z();
        if (bx >= box_min_x && bx <= box_max_x && by >= box_min_y
            && by <= box_max_y && bz >= box_min_z && bz <= box_max_z) {
          continue;
        }
      }

      pcl::PointXYZI pt{};
      if (is_in_odom) {
        const double dx = static_cast<double>(px) - sensor_origin.x;
        const double dy = static_cast<double>(py) - sensor_origin.y;
        const double sq_xy = dx * dx + dy * dy;
        if (sq_xy < self_radius_sq || sq_xy >= max_radius_sq) {
          continue;
        }
        pt.x = px;
        pt.y = py;
        pt.z = pz;
      } else {
        const double sq_sensor = static_cast<double>(px * px + py * py
                                                     + pz * pz);
        if (sq_sensor < self_radius_sq || sq_sensor >= max_radius_sq * 2.0) {
          continue;
        }
        pt.x = rot(0, 0) * px + rot(0, 1) * py + rot(0, 2) * pz + trans.x();
        pt.y = rot(1, 0) * px + rot(1, 1) * py + rot(1, 2) * pz + trans.y();
        pt.z = rot(2, 0) * px + rot(2, 1) * py + rot(2, 2) * pz + trans.z();
      }
      odom_cloud.push_back(pt);
    }

    last_stamp_ros_ = ros_stamp;
    has_ros_stamp_ = true;
    receiveFrame(odom_cloud, sensor_origin, center_ground_z, stamp_sec);
  }

  rclcpp::Time GroundGridNode::outputStamp() const {
    if (has_ros_stamp_) {
      return last_stamp_ros_;
    }
    return rclcpp::Time(
        static_cast<int64_t>(last_stamp_sec_ * NANOSECONDS_PER_SECOND));
  }

  bool GroundGridNode::isInsideReceiveBand(double z_rel_lidar,
                                           double horizontal_dist) const {
    const double z_margin = config_.distance_ratio_z * horizontal_dist;
    return z_rel_lidar > config_.min_relative_z - z_margin
           && z_rel_lidar < config_.max_relative_z + z_margin;
  }

  void GroundGridNode::buildDownsampledReturns(
      const pcl::PointCloud<pcl::PointXYZI>& frame,
      const guga_common::Point3d& lidar_position) {
    // Keep the farthest return per 0.5-deg azimuth bin so Nav2 2D raytrace
    // gets complete 360-deg clearing coverage at O(720) instead of O(60000).
    std::array<pcl::PointXYZI, RETURN_AZIMUTH_BINS> farthest_points{};
    std::array<double, RETURN_AZIMUTH_BINS> max_dist_sq{};
    max_dist_sq.fill(-1.0);

    for (const auto& point : frame.points) {
      const double dx = static_cast<double>(point.x) - lidar_position.x;
      const double dy = static_cast<double>(point.y) - lidar_position.y;
      const double dist_sq = dx * dx + dy * dy;
      double angle = std::atan2(dy, dx);
      if (angle < 0.0) {
        angle += TWO_PI;
      }
      int bin = static_cast<int>(angle / TWO_PI
                                 * static_cast<double>(RETURN_AZIMUTH_BINS));
      bin = std::clamp(bin, 0, RETURN_AZIMUTH_BINS - 1);
      if (dist_sq > max_dist_sq[static_cast<size_t>(bin)]) {
        max_dist_sq[static_cast<size_t>(bin)] = dist_sq;
        pcl::PointXYZI return_pt = point;
        return_pt.intensity = 0.0f;
        farthest_points[static_cast<size_t>(bin)] = return_pt;
      }
    }

    frame_return_cloud_.clear();
    frame_return_cloud_.reserve(RETURN_AZIMUTH_BINS);
    for (int bin = 0; bin < RETURN_AZIMUTH_BINS; ++bin) {
      if (max_dist_sq[static_cast<size_t>(bin)] >= 0.0) {
        frame_return_cloud_.push_back(
            farthest_points[static_cast<size_t>(bin)]);
      }
    }
  }

  void GroundGridNode::receiveFrame(
      const pcl::PointCloud<pcl::PointXYZI>& cloud,
      const guga_common::Point3d& lidar_position, float center_ground_z,
      double timestamp_sec) {
    pending_lidar_position_ = lidar_position;
    pending_center_ground_z_ = center_ground_z;
    last_stamp_sec_ = timestamp_sec;

    const double max_radius = config_.dimension * HALF_DIMENSION_SCALE;
    pcl::PointCloud<pcl::PointXYZI> cropped_frame;
    cropped_frame.reserve(cloud.size());

    for (const auto& point : cloud.points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y)
          || !std::isfinite(point.z)) {
        continue;
      }

      const double horizontal_dist = std::hypot(
          static_cast<double>(point.x) - lidar_position.x,
          static_cast<double>(point.y) - lidar_position.y);
      const double z_rel_lidar = static_cast<double>(point.z)
                                 - lidar_position.z;
      if (horizontal_dist >= max_radius
          || !isInsideReceiveBand(z_rel_lidar, horizontal_dist)) {
        continue;
      }

      cropped_frame.push_back(point);
    }

    buildDownsampledReturns(cropped_frame, lidar_position);

    frame_window_.push_back(std::move(cropped_frame));
    while (static_cast<int>(frame_window_.size()) > config_.accumulate_frames) {
      frame_window_.pop_front();
    }

    has_pending_frame_ = true;
  }

  bool GroundGridNode::processFrame(
      const pcl::PointCloud<pcl::PointXYZI>& cloud,
      const guga_common::Point3d& lidar_position, double timestamp_sec) {
    lidar_position_ = lidar_position;
    has_ros_stamp_ = false;
    const float center_ground_z = static_cast<float>(
        lidar_position.z - config_.lidar_height_above_ground);
    receiveFrame(cloud, lidar_position, center_ground_z, timestamp_sec);
    return processOnce();
  }

  bool GroundGridNode::processOnce() {
    drainPendingScans();
    if (!has_pending_frame_) {
      return rclcpp::ok();
    }
    has_pending_frame_ = false;

    estimation_cloud_.clear();
    segmentation_cloud_.clear();

    size_t total_estimation_points{};
    for (const auto& frame : frame_window_) {
      total_estimation_points += frame.size();
    }
    estimation_cloud_.reserve(total_estimation_points);

    const size_t total_frames = frame_window_.size();
    const size_t obstacle_count = std::min(
        static_cast<size_t>(config_.obstacle_frames), total_frames);
    const size_t obstacle_start_idx = total_frames - obstacle_count;

    size_t total_segmentation_points{};
    for (size_t idx = obstacle_start_idx; idx < total_frames; ++idx) {
      total_segmentation_points += frame_window_[idx].size();
    }
    segmentation_cloud_.reserve(total_segmentation_points);

    for (size_t idx = 0; idx < total_frames; ++idx) {
      const auto& frame = frame_window_[idx];
      estimation_cloud_.points.insert(estimation_cloud_.points.end(),
                                      frame.points.begin(), frame.points.end());
      if (idx >= obstacle_start_idx) {
        segmentation_cloud_.points.insert(segmentation_cloud_.points.end(),
                                          frame.points.begin(),
                                          frame.points.end());
      }
    }
    estimation_cloud_.width = static_cast<uint32_t>(estimation_cloud_.size());
    estimation_cloud_.height = 1;
    estimation_cloud_.is_dense = true;

    segmentation_cloud_.width = static_cast<uint32_t>(
        segmentation_cloud_.size());
    segmentation_cloud_.height = 1;
    segmentation_cloud_.is_dense = true;

    const auto now_wall = std::chrono::steady_clock::now();
    bool publish_vis_now = true;
    if (config_.vis_publish_rate_hz > 0.0 && has_published_vis_) {
      const double min_period = 1.0 / config_.vis_publish_rate_hz;
      const double elapsed = std::chrono::duration<double>(
                                 now_wall - last_vis_publish_time_)
                                 .count();
      publish_vis_now = (elapsed >= min_period);
    }

    const bool need_vis_obstacles =
        publish_vis_now && pub_segmented_cloud_->get_subscription_count() > 0;
    segmentation_.processWithAnchor(
        estimation_cloud_, segmentation_cloud_, pending_lidar_position_,
        pending_center_ground_z_, grid_map_, raw_obstacle_cloud_, ground_cloud_,
        need_vis_obstacles ? &vis_obstacle_cloud_ : nullptr);

    Transform2D map_from_odom{};
    bool static_wall_active = false;
    if (config_.obstacle_filter.static_wall_mask_enable
        && obstacle_filter_.hasStaticMap() && isGicpFine()) {
      map_from_odom = lookupMapFromOdom();
      static_wall_active = map_from_odom.is_valid;
    }
    last_static_wall_mask_active_ = static_wall_active;

    if (config_.obstacle_filter.log_odds_enable
        || config_.obstacle_filter.static_wall_mask_enable) {
      obstacle_filter_.update(raw_obstacle_cloud_, frame_return_cloud_,
                              pending_lidar_position_, map_from_odom,
                              static_wall_active, obstacle_cloud_,
                              &masked_wall_cloud_);
    } else {
      obstacle_cloud_ = raw_obstacle_cloud_;
      masked_wall_cloud_.clear();
    }

    publishCloud(pub_terrain_map_, obstacle_cloud_);
    publishCloud(pub_terrain_returns_, frame_return_cloud_);
    if (publish_vis_now) {
      publishOutputs();
      last_vis_publish_time_ = now_wall;
      has_published_vis_ = true;
    }
    return rclcpp::ok();
  }

  void GroundGridNode::publishOutputs() {
    if (pub_ground_cloud_->get_subscription_count() > 0) {
      publishCloud(pub_ground_cloud_, ground_cloud_);
    }
    if (pub_segmented_cloud_->get_subscription_count() > 0) {
      publishSegmentedCloud();
    }
    if (pub_elevation_grid_->get_subscription_count() > 0) {
      publishElevationGrid();
    }
    if (pub_elevation_mesh_->get_subscription_count() > 0) {
      publishElevationMesh();
    }
    if (pub_self_filter_box_->get_subscription_count() > 0) {
      publishSelfFilterBox();
    }
    if (pub_obstacle_grid_->get_subscription_count() > 0) {
      publishObstacleGrid();
    }
    if (pub_masked_wall_cloud_->get_subscription_count() > 0) {
      publishCloud(pub_masked_wall_cloud_, masked_wall_cloud_);
    }
  }

  void GroundGridNode::publishSegmentedCloud() {
    pcl::PointCloud<pcl::PointXYZRGB> rgb_cloud;
    rgb_cloud.reserve(ground_cloud_.size() + vis_obstacle_cloud_.size());

    for (const auto& pt : ground_cloud_.points) {
      pcl::PointXYZRGB colored{};
      colored.x = pt.x;
      colored.y = pt.y;
      colored.z = pt.z;
      colored.r = GROUND_RGB_R;
      colored.g = GROUND_RGB_G;
      colored.b = GROUND_RGB_B;
      rgb_cloud.push_back(colored);
    }
    for (const auto& pt : vis_obstacle_cloud_.points) {
      pcl::PointXYZRGB colored{};
      colored.x = pt.x;
      colored.y = pt.y;
      colored.z = pt.z;
      colored.r = OBSTACLE_RGB_R;
      colored.g = OBSTACLE_RGB_G;
      colored.b = OBSTACLE_RGB_B;
      rgb_cloud.push_back(colored);
    }

    rgb_cloud.width = static_cast<uint32_t>(rgb_cloud.size());
    rgb_cloud.height = 1;
    rgb_cloud.is_dense = true;

    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(rgb_cloud, msg);
    msg.header.stamp = outputStamp();
    msg.header.frame_id = config_.odom_frame;
    pub_segmented_cloud_->publish(msg);
  }

  void GroundGridNode::publishCloud(
      const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& pub,
      const pcl::PointCloud<pcl::PointXYZI>& cloud) {
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(cloud, msg);
    msg.header.stamp = outputStamp();
    msg.header.frame_id = config_.odom_frame;
    pub->publish(msg);
  }

  void GroundGridNode::publishElevationGrid() {
    if (!grid_map_.isInitialized()) {
      return;
    }

    nav_msgs::msg::OccupancyGrid grid_msg;
    grid_msg.header.stamp = outputStamp();
    grid_msg.header.frame_id = config_.odom_frame;

    const int grid_size = grid_map_.size();
    const double resolution = grid_map_.resolution();
    const double half_span = static_cast<double>(grid_size) * resolution * 0.5;

    grid_msg.info.resolution = static_cast<float>(resolution);
    grid_msg.info.width = static_cast<uint32_t>(grid_size);
    grid_msg.info.height = static_cast<uint32_t>(grid_size);
    grid_msg.info.origin.position.x = grid_map_.centerX() - half_span;
    grid_msg.info.origin.position.y = grid_map_.centerY() - half_span;
    grid_msg.info.origin.position.z = static_cast<double>(
        pending_center_ground_z_);
    grid_msg.info.origin.orientation.w = 1.0;

    grid_msg.data.resize(static_cast<size_t>(grid_size * grid_size));
    const Eigen::MatrixXf& confidence = grid_map_.groundPatch();
    for (int row = 0; row < grid_size; ++row) {
      for (int col = 0; col < grid_size; ++col) {
        const float clamped = std::clamp(confidence(row, col), 0.0f, 1.0f)
                              * OCCUPANCY_CONFIDENCE_SCALE;
        const int8_t value = static_cast<int8_t>(
            std::clamp(static_cast<int>(std::lround(clamped)), 0,
                       static_cast<int>(MAX_OCCUPANCY_VALUE)));
        grid_msg.data[static_cast<size_t>(row * grid_size + col)] = value;
      }
    }
    pub_elevation_grid_->publish(grid_msg);
  }

  void GroundGridNode::publishElevationMesh() {
    if (!grid_map_.isInitialized()) {
      return;
    }

    const int grid_size = grid_map_.size();
    const Eigen::MatrixXf& ground = grid_map_.ground();
    const Eigen::MatrixXf& confidence = grid_map_.groundPatch();

    float z_min = std::numeric_limits<float>::max();
    float z_max = std::numeric_limits<float>::lowest();
    for (int row = 0; row < grid_size; ++row) {
      for (int col = 0; col < grid_size; ++col) {
        if (confidence(row, col) >= MESH_MIN_CONFIDENCE) {
          const float z = ground(row, col);
          z_min = std::min(z_min, z);
          z_max = std::max(z_max, z);
        }
      }
    }

    visualization_msgs::msg::Marker marker;
    marker.header.stamp = outputStamp();
    marker.header.frame_id = config_.odom_frame;
    marker.ns = "groundgrid_elevation";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 1.0;
    marker.scale.y = 1.0;
    marker.scale.z = 1.0;

    if (z_min > z_max) {
      pub_elevation_mesh_->publish(marker);
      return;
    }

    const float z_mid = 0.5f * (z_min + z_max);
    const float half_span = std::max(0.5f * (z_max - z_min),
                                     0.5f * MESH_MIN_ELEVATION_SPAN);
    const float norm_min = z_mid - half_span;
    const float inv_span = 1.0f / (2.0f * half_span);

    const size_t approx_quads = static_cast<size_t>((grid_size - 1)
                                                    * (grid_size - 1));
    marker.points.reserve(approx_quads * 6);
    marker.colors.reserve(approx_quads * 6);

    auto makeVertex = [&](int row, int col) {
      geometry_msgs::msg::Point pt;
      grid_map_.gridToWorld(row, col, pt.x, pt.y);
      pt.z = static_cast<double>(ground(row, col));
      return pt;
    };

    auto pushTriangle = [&](const geometry_msgs::msg::Point& a,
                            const geometry_msgs::msg::Point& b,
                            const geometry_msgs::msg::Point& c) {
      const float shade = computeTriangleShade(a, b, c);
      marker.points.push_back(a);
      marker.points.push_back(b);
      marker.points.push_back(c);
      marker.colors.push_back(terrainTint(
          (static_cast<float>(a.z) - norm_min) * inv_span, shade, MESH_ALPHA));
      marker.colors.push_back(terrainTint(
          (static_cast<float>(b.z) - norm_min) * inv_span, shade, MESH_ALPHA));
      marker.colors.push_back(terrainTint(
          (static_cast<float>(c.z) - norm_min) * inv_span, shade, MESH_ALPHA));
    };

    for (int row = 0; row < grid_size - 1; ++row) {
      for (int col = 0; col < grid_size - 1; ++col) {
        const float max_conf = std::max(
            {confidence(row, col), confidence(row, col + 1),
             confidence(row + 1, col), confidence(row + 1, col + 1)});
        if (max_conf < MESH_MIN_CONFIDENCE) {
          continue;
        }
        const auto p00 = makeVertex(row, col);
        const auto p01 = makeVertex(row, col + 1);
        const auto p10 = makeVertex(row + 1, col);
        const auto p11 = makeVertex(row + 1, col + 1);
        pushTriangle(p00, p01, p11);
        pushTriangle(p00, p11, p10);
      }
    }

    pub_elevation_mesh_->publish(marker);
  }

  void GroundGridNode::publishSelfFilterBox() {
    visualization_msgs::msg::MarkerArray array;
    const rclcpp::Time stamp = outputStamp();

    if (!config_.self_filter_box_enable || config_.self_filter_frame.empty()) {
      visualization_msgs::msg::Marker del;
      del.header.stamp = stamp;
      del.header.frame_id = config_.self_filter_frame.empty()
                                ? config_.odom_frame
                                : config_.self_filter_frame;
      del.ns = "groundgrid_self_filter_box";
      del.action = visualization_msgs::msg::Marker::DELETEALL;
      array.markers.push_back(del);
      pub_self_filter_box_->publish(array);
      return;
    }

    const double cx = config_.self_filter_box_center[0];
    const double cy = config_.self_filter_box_center[1];
    const double cz = config_.self_filter_box_center[2];
    const double lx = config_.self_filter_box_size[0];
    const double ly = config_.self_filter_box_size[1];
    const double lz = config_.self_filter_box_size[2];

    visualization_msgs::msg::Marker cube;
    cube.header.stamp = stamp;
    cube.header.frame_id = config_.self_filter_frame;
    cube.ns = "groundgrid_self_filter_box";
    cube.id = 0;
    cube.type = visualization_msgs::msg::Marker::CUBE;
    cube.action = visualization_msgs::msg::Marker::ADD;
    cube.pose.position.x = cx;
    cube.pose.position.y = cy;
    cube.pose.position.z = cz;
    cube.pose.orientation.w = 1.0;
    cube.scale.x = lx;
    cube.scale.y = ly;
    cube.scale.z = lz;
    cube.color.r = 0.0f;
    cube.color.g = 0.85f;
    cube.color.b = 1.0f;
    cube.color.a = SELF_BOX_FILL_ALPHA;
    array.markers.push_back(cube);

    visualization_msgs::msg::Marker edges;
    edges.header.stamp = stamp;
    edges.header.frame_id = config_.self_filter_frame;
    edges.ns = "groundgrid_self_filter_box";
    edges.id = 1;
    edges.type = visualization_msgs::msg::Marker::LINE_LIST;
    edges.action = visualization_msgs::msg::Marker::ADD;
    edges.pose.orientation.w = 1.0;
    edges.scale.x = SELF_BOX_EDGE_WIDTH;
    edges.color.r = 0.0f;
    edges.color.g = 0.95f;
    edges.color.b = 1.0f;
    edges.color.a = SELF_BOX_EDGE_ALPHA;

    const double hx = lx * HALF_DIMENSION_SCALE;
    const double hy = ly * HALF_DIMENSION_SCALE;
    const double hz = lz * HALF_DIMENSION_SCALE;
    auto corner = [&](double sx, double sy, double sz) {
      geometry_msgs::msg::Point p;
      p.x = cx + sx * hx;
      p.y = cy + sy * hy;
      p.z = cz + sz * hz;
      return p;
    };
    const std::array<geometry_msgs::msg::Point, 8> c = {
        corner(-1, -1, -1), corner(1, -1, -1), corner(1, 1, -1),
        corner(-1, 1, -1),  corner(-1, -1, 1), corner(1, -1, 1),
        corner(1, 1, 1),    corner(-1, 1, 1),
    };
    constexpr std::array<std::pair<int, int>, 12> EDGE_INDICES = {
        {
         {0, 1},
         {1, 2},
         {2, 3},
         {3, 0},
         {4, 5},
         {5, 6},
         {6, 7},
         {7, 4},
         {0, 4},
         {1, 5},
         {2, 6},
         {3, 7},
         }
    };
    edges.points.reserve(EDGE_INDICES.size() * 2);
    for (const auto& [a, b] : EDGE_INDICES) {
      edges.points.push_back(c[static_cast<size_t>(a)]);
      edges.points.push_back(c[static_cast<size_t>(b)]);
    }
    array.markers.push_back(edges);

    visualization_msgs::msg::Marker center_dot;
    center_dot.header.stamp = stamp;
    center_dot.header.frame_id = config_.self_filter_frame;
    center_dot.ns = "groundgrid_self_filter_box";
    center_dot.id = 2;
    center_dot.type = visualization_msgs::msg::Marker::SPHERE;
    center_dot.action = visualization_msgs::msg::Marker::ADD;
    center_dot.pose.position.x = cx;
    center_dot.pose.position.y = cy;
    center_dot.pose.position.z = cz;
    center_dot.pose.orientation.w = 1.0;
    center_dot.scale.x = SELF_BOX_CENTER_DIAMETER;
    center_dot.scale.y = SELF_BOX_CENTER_DIAMETER;
    center_dot.scale.z = SELF_BOX_CENTER_DIAMETER;
    center_dot.color.r = 1.0f;
    center_dot.color.g = 0.90f;
    center_dot.color.b = 0.0f;
    center_dot.color.a = 1.0f;
    array.markers.push_back(center_dot);

    pub_self_filter_box_->publish(array);
  }

  void GroundGridNode::publishObstacleGrid() {
    if (!obstacle_filter_.isInitialized()) {
      return;
    }

    nav_msgs::msg::OccupancyGrid grid_msg;
    grid_msg.header.stamp = outputStamp();
    grid_msg.header.frame_id = config_.odom_frame;

    const int grid_size = obstacle_filter_.size();
    const double resolution = obstacle_filter_.resolution();
    const double half_span = static_cast<double>(grid_size) * resolution
                             * HALF_DIMENSION_SCALE;

    grid_msg.info.resolution = static_cast<float>(resolution);
    grid_msg.info.width = static_cast<uint32_t>(grid_size);
    grid_msg.info.height = static_cast<uint32_t>(grid_size);
    grid_msg.info.origin.position.x = obstacle_filter_.centerX() - half_span;
    grid_msg.info.origin.position.y = obstacle_filter_.centerY() - half_span;
    grid_msg.info.origin.position.z = static_cast<double>(
        pending_center_ground_z_);
    grid_msg.info.origin.orientation.w = 1.0;

    const auto& log_odds = obstacle_filter_.logOdds();
    const auto& occupied = obstacle_filter_.occupied();
    const float occ_thresh = std::max(
        obstacle_filter_.config().log_odds_occ_threshold, 1.0e-3f);
    const size_t total = static_cast<size_t>(grid_size)
                         * static_cast<size_t>(grid_size);
    grid_msg.data.resize(total, UNKNOWN_OCCUPANCY_VALUE);

    for (size_t idx = 0; idx < total; ++idx) {
      if (occupied[idx] != 0) {
        grid_msg.data[idx] = MAX_OCCUPANCY_VALUE;
      } else if (log_odds[idx] > 0.0f) {
        const float ratio = std::clamp(log_odds[idx] / occ_thresh, 0.0f, 1.0f);
        const int scaled = static_cast<int>(std::lround(
            ratio * static_cast<float>(CANDIDATE_MAX_OCCUPANCY_VALUE)));
        grid_msg.data[idx] = static_cast<int8_t>(std::clamp(
            scaled, 1, static_cast<int>(CANDIDATE_MAX_OCCUPANCY_VALUE)));
      } else if (log_odds[idx] < FREE_LOG_ODDS_DISPLAY_EPS) {
        grid_msg.data[idx] = FREE_OCCUPANCY_VALUE;
      }
    }

    pub_obstacle_grid_->publish(grid_msg);
  }

}  // namespace groundgrid

RCLCPP_COMPONENTS_REGISTER_NODE(groundgrid::GroundGridNode)
