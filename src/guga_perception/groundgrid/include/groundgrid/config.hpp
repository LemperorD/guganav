/*
 * Derived from dcmlr/groundgrid (BSD-3-Clause)
 * Copyright 2023 Dahlem Center for Machine Learning and Robotics, Freie
 * Universität Berlin Copyright 2026 guganav contributors
 */

#pragma once

#include "groundgrid/obstacle_grid_filter.hpp"

#include <array>
#include <string>

namespace groundgrid {

  struct GroundGridConfig {
    std::string scan_topic{"registered_scan"};
    std::string map_frame{"map"};
    std::string odom_frame{"odom"};
    std::string base_frame{"base_footprint"};
    std::string self_filter_frame{"gimbal_yaw_odom"};
    std::string static_map_topic{"map"};
    std::string gicp_state_topic{"gicp_state"};

    double dimension{12.0};
    double resolution{0.15};

    int accumulate_frames{5};
    int obstacle_frames{3};
    int point_stride{1};

    double self_filter_radius{0.38};
    bool self_filter_box_enable{false};
    std::array<double, 3> self_filter_box_center{0.0, 0.0, 0.10};
    std::array<double, 3> self_filter_box_size{0.56, 0.56, 0.42};
    double lidar_height_above_ground{0.18};
    double min_relative_z{-1.5};
    double max_relative_z{2.5};
    double distance_ratio_z{0.3};

    double min_distance{0.38};
    double patch_size_change_distance{3.5};
    double vertical_point_ang_dist{0.0034906585};
    double expected_points_scale{0.20};

    int point_count_cell_variance_threshold{6};
    double distance_factor{0.0001};
    double minimum_distance_factor{0.0012};
    double ground_patch_detection_minimum_point_count_threshold{0.25};
    double occupied_cells_point_count_factor{20.0};
    double occupied_cells_decrease_factor{5.0};

    double outlier_tolerance{0.1};
    double min_outlier_detection_ground_confidence{1.25};

    double min_point_height_threshold{0.10};
    double min_point_height_obstacle_threshold{0.05};
    double ceiling_clearance{0.62};
    double vis_max_obstacle_height{2.5};
    double vis_publish_rate_hz{10.0};
    double tf_wait_timeout_sec{0.5};

    bool is_drop_considered{false};
    bool scan_qos_best_effort{false};

    bool obstacle_filter_require_gicp_fine{true};
    double obstacle_filter_gicp_state_timeout_sec{3.0};
    ObstacleFilterConfig obstacle_filter{};
  };

}  // namespace groundgrid
