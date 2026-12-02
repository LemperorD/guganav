/*
 * Derived from dcmlr/groundgrid (BSD-3-Clause)
 * Copyright 2023 Dahlem Center for Machine Learning and Robotics, Freie
 * Universität Berlin Copyright 2026 guganav contributors
 */

#include "groundgrid/ground_segmentation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace groundgrid {

  namespace {

    constexpr double MIN_EXPECTED_CELL_DIST = 1.0;
    constexpr double MIN_ANGULAR_DIST = 1.0e-6;
    constexpr float OUTLIER_BELOW_GROUND_MARGIN = 0.2f;
    constexpr float MIN_RAY_DOWNWARD_DZ = -0.01f;
    constexpr float MIN_OCCLUDING_CONFIDENCE = 0.01f;
    constexpr float MIN_HEIGHT_EPSILON = 1.0e-4f;
    constexpr float MIN_VARIANCE_EPSILON = 1.0e-9f;
    constexpr float MIN_POINTS_FOR_GROUND_PATCH = 3.0f;
    constexpr float MAX_VAR_THRESHOLD_SCALE = 10.0f;
    constexpr float HIGH_CONFIDENCE_GUARD = 0.5f;
    constexpr float OLD_CONFIDENCE_WEIGHT = 2.0f;
    constexpr float FALLBACK_CONFIDENCE_STEP = 0.1f;
    constexpr float FALLBACK_CONFIDENCE_CAP = 0.5f;
    constexpr float MIN_DECAYED_CONFIDENCE = 0.001f;
    constexpr double TOLERANCE_DIST_MULTIPLIER = 5.0;
    constexpr int PATCH_BORDER_MARGIN = 2;
    constexpr int SMALL_PATCH_SIZE = 3;
    constexpr int LARGE_PATCH_SIZE = 5;
    constexpr int INTERPOLATION_BLOCK_SIZE = 3;
    constexpr int MIN_OUTLIER_START_STEPS = 2;
    constexpr float MIN_RAY_LENGTH = 1.0e-4f;
    constexpr float MAX_GROUND_STEP_UP = 0.14f;
    constexpr double MAX_STEP_CEILING_RATIO = 0.75;
    constexpr float INWARD_REF_CONF_EPS = 1.0e-6f;
    constexpr float MAX_DRIVABLE_SLOPE_TAN = 0.40402623f;  // tan(22 deg)
    constexpr float MAX_SLOPE_HEIGHT_MARGIN = 0.06f;

  }  // namespace

  GroundSegmentation::GroundSegmentation(const GroundGridConfig& config)
      : config_(config) {
  }

  void GroundSegmentation::updateConfig(const GroundGridConfig& config) {
    config_ = config;
    expected_grid_size_ = 0;
  }

  void GroundSegmentation::init(int grid_size, double resolution) {
    (void)resolution;
    expected_grid_size_ = grid_size;
    expected_points_.resize(grid_size, grid_size);

    const double center = static_cast<double>(grid_size - 1) * 0.5;
    const double ang_dist = std::max(config_.vertical_point_ang_dist,
                                     MIN_ANGULAR_DIST);

    for (int row = 0; row < grid_size; ++row) {
      for (int col = 0; col < grid_size; ++col) {
        const double dist_cells = std::hypot(static_cast<double>(row) - center,
                                             static_cast<double>(col) - center);
        const double safe_dist = std::max(dist_cells, MIN_EXPECTED_CELL_DIST);
        expected_points_(row, col) = static_cast<float>(
            config_.expected_points_scale * std::atan(1.0 / safe_dist)
            / ang_dist);
      }
    }
  }

  void GroundSegmentation::estimateGround(
      const pcl::PointCloud<pcl::PointXYZI>& cloud,
      const guga_common::Point3d& lidar_position, RollingGridMap& map) {
    const float center_ground_z = static_cast<float>(
        lidar_position.z - config_.lidar_height_above_ground);
    estimateGroundWithAnchor(cloud, lidar_position, center_ground_z, map);
  }

  void GroundSegmentation::estimateGroundWithAnchor(
      const pcl::PointCloud<pcl::PointXYZI>& cloud,
      const guga_common::Point3d& lidar_position, float center_ground_z,
      RollingGridMap& map) {
    map.move(lidar_position.x, lidar_position.y, center_ground_z);

    if (expected_grid_size_ != map.size()) {
      init(map.size(), map.resolution());
    }

    map.resetPerFrameLayers();
    insertCloud(cloud, lidar_position, map);
    detectAndInterpolateGround(map, center_ground_z);
  }

  void GroundSegmentation::process(
      const pcl::PointCloud<pcl::PointXYZI>& estimation_cloud,
      const pcl::PointCloud<pcl::PointXYZI>& segmentation_cloud,
      const guga_common::Point3d& lidar_position, RollingGridMap& map,
      pcl::PointCloud<pcl::PointXYZI>& obstacle_cloud,
      pcl::PointCloud<pcl::PointXYZI>& ground_cloud) {
    const float center_ground_z = static_cast<float>(
        lidar_position.z - config_.lidar_height_above_ground);
    processWithAnchor(estimation_cloud, segmentation_cloud, lidar_position,
                      center_ground_z, map, obstacle_cloud, ground_cloud,
                      nullptr);
  }

  void GroundSegmentation::processWithAnchor(
      const pcl::PointCloud<pcl::PointXYZI>& estimation_cloud,
      const pcl::PointCloud<pcl::PointXYZI>& segmentation_cloud,
      const guga_common::Point3d& lidar_position, float center_ground_z,
      RollingGridMap& map, pcl::PointCloud<pcl::PointXYZI>& obstacle_cloud,
      pcl::PointCloud<pcl::PointXYZI>& ground_cloud,
      pcl::PointCloud<pcl::PointXYZI>* vis_obstacle_cloud) {
    estimateGroundWithAnchor(estimation_cloud, lidar_position, center_ground_z,
                             map);
    segmentCloud(segmentation_cloud, lidar_position, map, obstacle_cloud,
                 ground_cloud, vis_obstacle_cloud);
  }

  bool GroundSegmentation::isOccludedOutlier(
      const pcl::PointXYZI& point, const guga_common::Point3d& lidar_position,
      const RollingGridMap& map) const {
    const float dx = point.x - static_cast<float>(lidar_position.x);
    const float dy = point.y - static_cast<float>(lidar_position.y);
    const float dz = point.z - static_cast<float>(lidar_position.z);
    const float length = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (length <= MIN_RAY_LENGTH) {
      return false;
    }

    const float dir_x = dx / length;
    const float dir_y = dy / length;
    const float dir_z = dz / length;
    if (dir_z >= MIN_RAY_DOWNWARD_DZ) {
      return false;
    }

    const Eigen::MatrixXf& ground_patch = map.groundPatch();
    const Eigen::MatrixXf& ground = map.ground();
    const int grid_size = map.size();
    const float step_size = static_cast<float>(map.resolution());
    const float max_step_dist = length - step_size;
    const float outlier_tol = static_cast<float>(config_.outlier_tolerance);
    const float min_conf = static_cast<float>(
        config_.min_outlier_detection_ground_confidence);

    for (float travel = static_cast<float>(MIN_OUTLIER_START_STEPS) * step_size;
         travel < max_step_dist; travel += step_size) {
      const double sample_x = lidar_position.x
                              + static_cast<double>(travel * dir_x);
      const double sample_y = lidar_position.y
                              + static_cast<double>(travel * dir_y);
      const GridCoord hit = map.worldToGrid(sample_x, sample_y);
      if (!hit.is_valid || hit.row <= 0 || hit.col <= 0
          || hit.row >= grid_size - 1 || hit.col >= grid_size - 1) {
        continue;
      }

      const float block_conf = ground_patch
                                   .block<SMALL_PATCH_SIZE, SMALL_PATCH_SIZE>(
                                       hit.row - 1, hit.col - 1)
                                   .sum();
      const float ray_z = static_cast<float>(lidar_position.z) + travel * dir_z;
      if (block_conf > min_conf
          && ground_patch(hit.row, hit.col) > MIN_OCCLUDING_CONFIDENCE
          && ground(hit.row, hit.col) >= ray_z + outlier_tol) {
        return true;
      }
    }
    return false;
  }

  void GroundSegmentation::insertCloud(
      const pcl::PointCloud<pcl::PointXYZI>& cloud,
      const guga_common::Point3d& lidar_position, RollingGridMap& map) {
    Eigen::MatrixXf& points_raw = map.pointsRaw();
    Eigen::MatrixXf& points = map.points();
    const Eigen::MatrixXf& ground = map.ground();
    Eigen::MatrixXf& ground_candidates = map.groundCandidates();
    Eigen::MatrixXf& mean_variance = map.meanVariance();
    Eigen::MatrixXf& max_ground_height = map.maxGroundHeight();
    Eigen::MatrixXf& min_ground_height = map.minGroundHeight();
    Eigen::MatrixXf& m2 = map.m2();

    const double min_dist_sq = config_.min_distance * config_.min_distance;
    const float lidar_z = static_cast<float>(lidar_position.z);
    const float ceiling_clearance = static_cast<float>(
        config_.ceiling_clearance);
    last_outlier_count_ = 0;

    struct ValidPoint {
      int row{};
      int col{};
      float z{};
    };
    std::vector<ValidPoint> valid_points;
    valid_points.reserve(cloud.size());

    // Pass 1: filter range / occluded sub-ground outliers and find each cell's
    // lowest point so overhead tunnel ceilings above (cell_min +
    // ceiling_clearance) do not pollute ground variance in Pass 2.
    for (const auto& point : cloud.points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y)
          || !std::isfinite(point.z)) {
        continue;
      }

      const GridCoord coord = map.worldToGrid(point.x, point.y);
      if (!coord.is_valid) {
        continue;
      }

      points_raw(coord.row, coord.col) += 1.0f;

      const double dx = static_cast<double>(point.x) - lidar_position.x;
      const double dy = static_cast<double>(point.y) - lidar_position.y;
      const double sq_dist = dx * dx + dy * dy;
      if (sq_dist < min_dist_sq) {
        continue;
      }

      const float old_ground_height = ground(coord.row, coord.col);
      if (point.z < old_ground_height - OUTLIER_BELOW_GROUND_MARGIN
          && isOccludedOutlier(point, lidar_position, map)) {
        ++last_outlier_count_;
        continue;
      }

      float& cell_min = min_ground_height(coord.row, coord.col);
      cell_min = std::min(cell_min, point.z);
      valid_points.push_back(ValidPoint{coord.row, coord.col, point.z});
    }

    // Pass 2: accumulate ground statistics only below (cell_min +
    // ceiling_clearance) so low tunnels / overhangs keep clean floor variance
    // while slopes and low obstacles remain intact.
    for (const auto& vp : valid_points) {
      const float cell_min_raw = min_ground_height(vp.row, vp.col);
      if (ceiling_clearance > 0.0f
          && vp.z >= cell_min_raw + ceiling_clearance) {
        continue;
      }

      float& cell_points = points(vp.row, vp.col);
      float& cell_ground = ground_candidates(vp.row, vp.col);
      float& cell_mean = mean_variance(vp.row, vp.col);
      float& cell_m2 = m2(vp.row, vp.col);
      float& cell_max = max_ground_height(vp.row, vp.col);

      const float plane_dist = vp.z - lidar_z;
      if (cell_points == 0.0f) {
        cell_ground = vp.z;
        cell_mean = plane_dist;
        cell_m2 = 0.0f;
      } else {
        const float next_count = cell_points + 1.0f;
        cell_ground = (vp.z + cell_points * cell_ground) / next_count;
        const float delta = plane_dist - cell_mean;
        cell_mean += delta / next_count;
        cell_m2 += delta * (plane_dist - cell_mean);
      }

      cell_max = std::max(cell_max, vp.z);
      cell_points += 1.0f;
    }

    // Preserve GroundGrid's small epsilon offset on occupied min_ground_height
    // cells.
    const int grid_size = map.size();
    for (int row = 0; row < grid_size; ++row) {
      for (int col = 0; col < grid_size; ++col) {
        if (points(row, col) > 0.0f) {
          min_ground_height(row, col) -= MIN_HEIGHT_EPSILON;
        }
      }
    }
  }

  float GroundSegmentation::computeInwardGroundRef(
      const RollingGridMap& map, const Eigen::MatrixXi& observed_ground,
      int row, int col, int radius, bool& has_inward_support) const {
    const Eigen::MatrixXf& ground = map.ground();
    const Eigen::MatrixXf& ground_patch = map.groundPatch();
    const int center = map.centerIndex();

    float weighted_sum{};
    float weight_sum{};
    float supported_sum{};
    float supported_weight{};
    has_inward_support = false;

    for (int dr = -1; dr <= 1; ++dr) {
      for (int dc = -1; dc <= 1; ++dc) {
        if (dr == 0 && dc == 0) {
          continue;
        }
        const int nr = row + dr;
        const int nc = col + dc;
        const int ring = std::max(std::abs(nr - center), std::abs(nc - center));
        if (ring < radius) {
          const float w = ground_patch(nr, nc) + INWARD_REF_CONF_EPS;
          weighted_sum += w * ground(nr, nc);
          weight_sum += w;
          if (observed_ground(nr, nc) != 0) {
            has_inward_support = true;
            supported_sum += w * ground(nr, nc);
            supported_weight += w;
          }
        }
      }
    }
    if (has_inward_support && supported_weight > 0.0f) {
      return supported_sum / supported_weight;
    }
    return weight_sum > 0.0f ? (weighted_sum / weight_sum) : ground(row, col);
  }

  void GroundSegmentation::detectAndInterpolateGround(
      RollingGridMap& map, float center_ground_z) const {
    const Eigen::MatrixXf& m2 = map.m2();
    const Eigen::MatrixXf& points = map.points();
    Eigen::MatrixXf& variance = map.variance();

    variance = m2.array().cwiseQuotient(points.array()
                                        + std::numeric_limits<float>::min());

    Eigen::MatrixXf& ground = map.ground();
    Eigen::MatrixXf& ground_patch = map.groundPatch();
    const int grid_size = map.size();
    const int center = map.centerIndex();
    const double resolution_sq = map.resolution() * map.resolution();
    const double patch_change_sq = config_.patch_size_change_distance
                                   * config_.patch_size_change_distance;

    // Tracks cells backed by a continuous chain of real ground detections from
    // the robot's base outward, preventing tilted-LiDAR rear blind zones from
    // accepting floating tunnel lintels or wall waists as elevated ground.
    Eigen::MatrixXi observed_ground = Eigen::MatrixXi::Zero(grid_size,
                                                            grid_size);
    ground_patch(center, center) = 1.0f;
    ground(center, center) = center_ground_z;
    observed_ground(center, center) = 1;

    // Allow a small optical dead-zone ring around the robot center
    // (min_distance
    // + self_filter_radius) to seed the first real ground ring on flat/sloped
    // terrain without breaking ramp continuity.
    const int seed_radius = std::max(
        1, static_cast<int>(std::ceil(
               std::max(config_.min_distance, config_.self_filter_radius)
               / map.resolution()))
               + 1);

    auto processCell = [&](int row, int col, int radius) {
      if (row >= PATCH_BORDER_MARGIN && row < grid_size - PATCH_BORDER_MARGIN
          && col >= PATCH_BORDER_MARGIN
          && col < grid_size - PATCH_BORDER_MARGIN) {
        bool has_inward_support = false;
        const float inward_ref = computeInwardGroundRef(
            map, observed_ground, row, col, radius, has_inward_support);
        if (radius <= seed_radius) {
          has_inward_support = true;
        }
        const double dr = static_cast<double>(row - center);
        const double dc = static_cast<double>(col - center);
        const double sq_dist = (dr * dr + dc * dc) * resolution_sq;
        const bool accepted =
            sq_dist <= patch_change_sq ? detectGroundPatch<SMALL_PATCH_SIZE>(
                map, row, col, inward_ref, center_ground_z, has_inward_support)
                                       : detectGroundPatch<LARGE_PATCH_SIZE>(
                                           map, row, col, inward_ref,
                                           center_ground_z, has_inward_support);
        if (accepted) {
          observed_ground(row, col) = 1;
        }
      }
      interpolateCell(map, row, col);
    };

    for (int radius = 1; radius < center; ++radius) {
      const int min_idx = center - radius;
      const int max_idx = center + radius;

      for (int col = min_idx; col < max_idx; ++col) {
        processCell(min_idx, col, radius);
      }
      for (int row = min_idx; row < max_idx; ++row) {
        processCell(row, max_idx, radius);
      }
      for (int col = max_idx; col > min_idx; --col) {
        processCell(max_idx, col, radius);
      }
      for (int row = max_idx; row > min_idx; --row) {
        processCell(row, min_idx, radius);
      }
    }
  }

  template <int PATCH_SIZE>
  bool GroundSegmentation::detectGroundPatch(RollingGridMap& map, int row,
                                             int col, float inward_ref,
                                             float center_ground_z,
                                             bool has_inward_support) const {
    Eigen::MatrixXf& ground = map.ground();
    Eigen::MatrixXf& ground_patch = map.groundPatch();
    const Eigen::MatrixXf& variance_layer = map.variance();
    const Eigen::MatrixXf& min_height_layer = map.minGroundHeight();
    const Eigen::MatrixXf& points_layer = map.points();

    constexpr int HALF_PATCH = PATCH_SIZE / 2;
    const auto points_block = points_layer.block<PATCH_SIZE, PATCH_SIZE>(
        row - HALF_PATCH, col - HALF_PATCH);
    const float points_block_sum = points_block.sum();
    const float expected_count = expected_points_(row, col);
    const float min_threshold = static_cast<float>(
        config_.ground_patch_detection_minimum_point_count_threshold);

    const float min_required_points = std::max(
        std::floor(min_threshold * static_cast<float>(PATCH_SIZE)
                   * expected_count),
        MIN_POINTS_FOR_GROUND_PATCH);
    if (points_block_sum < min_required_points) {
      return false;
    }

    const int center = map.centerIndex();
    const double dr = static_cast<double>(row - center);
    const double dc = static_cast<double>(col - center);
    const double sq_dist = (dr * dr + dc * dc) * map.resolution()
                           * map.resolution();

    const float min_dist_fac = static_cast<float>(
        config_.minimum_distance_factor);
    const float dist_fac = static_cast<float>(config_.distance_factor);
    const float min_var_sq = min_dist_fac * min_dist_fac;
    const float max_var_sq = (min_dist_fac * MAX_VAR_THRESHOLD_SCALE)
                             * (min_dist_fac * MAX_VAR_THRESHOLD_SCALE);
    const float var_threshold_sq = std::min(
        std::max(static_cast<float>(sq_dist) * dist_fac * dist_fac, min_var_sq),
        max_var_sq);

    const auto var_block = variance_layer.block<PATCH_SIZE, PATCH_SIZE>(
        row - HALF_PATCH, col - HALF_PATCH);
    const auto min_block = min_height_layer.block<PATCH_SIZE, PATCH_SIZE>(
        row - HALF_PATCH, col - HALF_PATCH);

    const float center_points = points_block(HALF_PATCH, HALF_PATCH);
    const float center_variance = var_block(HALF_PATCH, HALF_PATCH);
    const float local_min = min_block.minCoeff();
    const float max_step_up =
        config_.ceiling_clearance > 0.0 ? std::min(
            MAX_GROUND_STEP_UP, static_cast<float>(config_.ceiling_clearance
                                                   * MAX_STEP_CEILING_RATIO))
                                        : MAX_GROUND_STEP_UP;
    const float dist_m = static_cast<float>(std::sqrt(sq_dist));
    const float max_drivable_z = center_ground_z
                                 + dist_m * MAX_DRIVABLE_SLOPE_TAN
                                 + MAX_SLOPE_HEIGHT_MARGIN;

    const float patch_max_z = std::min(
        std::min(local_min, inward_ref) + max_step_up, max_drivable_z);

    // Reject floating overhangs / lintels whose center cell sits abruptly above
    // nearby floor cells or the established inward ground.
    if (center_points > 0.0f
        && min_block(HALF_PATCH, HALF_PATCH) > patch_max_z) {
      if (local_min < ground(row, col) && local_min <= inward_ref + max_step_up
          && local_min <= max_drivable_z) {
        ground(row, col) = local_min;
        ground_patch(row, col) = std::min(
            ground_patch(row, col) + FALLBACK_CONFIDENCE_STEP,
            FALLBACK_CONFIDENCE_CAP);
      }
      return false;
    }

    const float max_var =
        center_points >= static_cast<float>(
            config_.point_count_cell_variance_threshold)
            ? center_variance
            : points_block.array().cwiseProduct(var_block.array()).sum()
                  / points_block_sum;

    float weighted_min_sum{};
    float valid_patch_points{};
    for (int r = 0; r < PATCH_SIZE; ++r) {
      for (int c = 0; c < PATCH_SIZE; ++c) {
        const float cell_pts = points_block(r, c);
        if (cell_pts > 0.0f && min_block(r, c) <= patch_max_z) {
          weighted_min_sum += cell_pts * min_block(r, c);
          valid_patch_points += cell_pts;
        }
      }
    }
    if (valid_patch_points < min_required_points) {
      return false;
    }
    const float ground_level = weighted_min_sum / valid_patch_points;

    // Reject disconnected overhead surfaces (e.g., tunnel lintels with a floor
    // scan-ring gap directly underneath) that jump above the established inward
    // ground or exceed physical drivable slope bounds.
    if (ground_level > inward_ref + max_step_up
        || ground_level > max_drivable_z) {
      return false;
    }

    // Across a tilted-LiDAR blind sector (no observed inner ground chain),
    // forbid climbing upward onto elevated wall waists or tunnel lintels.
    if (!has_inward_support && ground_level > center_ground_z + max_step_up) {
      return false;
    }

    float& old_confidence = ground_patch(row, col);
    float& old_ground_height = ground(row, col);
    const float ground_diff = std::max(
        (ground_level - old_ground_height)
            * (OLD_CONFIDENCE_WEIGHT * old_confidence),
        1.0f);

    const float outlier_tol = static_cast<float>(config_.outlier_tolerance);
    if (old_confidence > HIGH_CONFIDENCE_GUARD
        && ground_level >= old_ground_height + outlier_tol) {
      return false;
    }

    const float required_points = ground_diff * expected_count
                                  * static_cast<float>(PATCH_SIZE)
                                  * min_threshold;
    if (var_threshold_sq > max_var * max_var && max_var >= 0.0f
        && valid_patch_points > required_points) {
      const float occ_factor = static_cast<float>(
          config_.occupied_cells_point_count_factor);
      const float new_confidence = std::min(valid_patch_points / occ_factor,
                                            1.0f);
      old_ground_height =
          (ground_level * new_confidence
           + old_confidence * old_ground_height * OLD_CONFIDENCE_WEIGHT)
          / (new_confidence + old_confidence * OLD_CONFIDENCE_WEIGHT);
      old_confidence = std::min(
          (valid_patch_points / (occ_factor * OLD_CONFIDENCE_WEIGHT)
           + old_confidence)
              / OLD_CONFIDENCE_WEIGHT,
          1.0f);
      return true;
    }
    if (local_min < old_ground_height && local_min <= inward_ref + max_step_up
        && local_min <= max_drivable_z) {
      old_ground_height = local_min;
      old_confidence = std::min(old_confidence + FALLBACK_CONFIDENCE_STEP,
                                FALLBACK_CONFIDENCE_CAP);
    }
    return false;
  }

  void GroundSegmentation::interpolateCell(RollingGridMap& map, int row,
                                           int col) const {
    Eigen::MatrixXf& ground = map.ground();
    Eigen::MatrixXf& ground_patch = map.groundPatch();

    const auto conf_block =
        ground_patch.block<INTERPOLATION_BLOCK_SIZE, INTERPOLATION_BLOCK_SIZE>(
            row - 1, col - 1);
    const auto ground_block =
        ground.block<INTERPOLATION_BLOCK_SIZE, INTERPOLATION_BLOCK_SIZE>(
            row - 1, col - 1);

    float& height = ground(row, col);
    float& confidence = ground_patch(row, col);

    const float conf_sum = conf_block.sum() + std::numeric_limits<float>::min();
    const float avg_height = conf_block.cwiseProduct(ground_block).sum()
                             / conf_sum;
    height = (1.0f - confidence) * avg_height + confidence * height;

    const int center = map.centerIndex();
    const double dr = static_cast<double>(row - center);
    const double dc = static_cast<double>(col - center);
    const double sq_dist = (dr * dr + dc * dc) * map.resolution()
                           * map.resolution();
    const double min_dist_sq = config_.min_distance * config_.min_distance;

    if (sq_dist > min_dist_sq && config_.occupied_cells_decrease_factor > 0.0) {
      const float decrease_factor = static_cast<float>(
          config_.occupied_cells_decrease_factor);
      confidence = std::max(confidence - confidence / decrease_factor,
                            MIN_DECAYED_CONFIDENCE);
    }
  }

  double GroundSegmentation::computePointTolerance(double horizontal_distance,
                                                   float cell_variance) const {
    const double base_thresh = config_.min_point_height_threshold;
    const double obs_thresh = config_.min_point_height_obstacle_threshold;
    if (cell_variance <= MIN_VARIANCE_EPSILON) {
      return base_thresh;
    }

    const double min_dist_fac = config_.minimum_distance_factor
                                * TOLERANCE_DIST_MULTIPLIER;
    const double scaled = (min_dist_fac * horizontal_distance
                           / static_cast<double>(cell_variance))
                          * base_thresh;
    return std::max(std::min(scaled, base_thresh), obs_thresh);
  }

  void GroundSegmentation::segmentCloud(
      const pcl::PointCloud<pcl::PointXYZI>& cloud,
      const guga_common::Point3d& lidar_position, const RollingGridMap& map,
      pcl::PointCloud<pcl::PointXYZI>& obstacle_cloud,
      pcl::PointCloud<pcl::PointXYZI>& ground_cloud,
      pcl::PointCloud<pcl::PointXYZI>* vis_obstacle_cloud) const {
    obstacle_cloud.clear();
    ground_cloud.clear();
    obstacle_cloud.reserve(cloud.size());
    ground_cloud.reserve(cloud.size());
    if (vis_obstacle_cloud != nullptr) {
      vis_obstacle_cloud->clear();
      vis_obstacle_cloud->reserve(cloud.size());
    }

    const Eigen::MatrixXf& ground = map.ground();
    const Eigen::MatrixXf& variance = map.variance();
    const int grid_size = map.size();
    const double ceiling_clearance = config_.ceiling_clearance;
    const double vis_max_height = config_.vis_max_obstacle_height;
    const bool is_drop_considered = config_.is_drop_considered;

    for (const auto& point : cloud.points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y)
          || !std::isfinite(point.z)) {
        continue;
      }

      const GridCoord coord = map.worldToGrid(point.x, point.y);
      if (!coord.is_valid || coord.row <= 0 || coord.col <= 0
          || coord.row >= grid_size - 1 || coord.col >= grid_size - 1) {
        continue;
      }

      const double ground_height = static_cast<double>(
          ground(coord.row, coord.col));
      const double height_above_ground = static_cast<double>(point.z)
                                         - ground_height;
      const double horizontal_dist = std::hypot(
          static_cast<double>(point.x) - lidar_position.x,
          static_cast<double>(point.y) - lidar_position.y);
      const double tolerance = computePointTolerance(
          horizontal_dist, variance(coord.row, coord.col));

      const double effective_height = is_drop_considered
                                          ? std::abs(height_above_ground)
                                          : height_above_ground;

      if (effective_height > tolerance) {
        if (height_above_ground < ceiling_clearance) {
          pcl::PointXYZI out_point = point;
          out_point.intensity = static_cast<float>(effective_height);
          obstacle_cloud.push_back(out_point);
        }
        if (vis_obstacle_cloud != nullptr
            && height_above_ground < vis_max_height) {
          pcl::PointXYZI vis_point = point;
          vis_point.intensity = static_cast<float>(effective_height);
          vis_obstacle_cloud->push_back(vis_point);
        }
      } else {
        pcl::PointXYZI out_point = point;
        out_point.intensity = static_cast<float>(height_above_ground);
        ground_cloud.push_back(out_point);
      }
    }
  }

  template bool GroundSegmentation::detectGroundPatch<3>(
      RollingGridMap& map, int row, int col, float inward_ref,
      float center_ground_z, bool has_inward_support) const;
  template bool GroundSegmentation::detectGroundPatch<5>(
      RollingGridMap& map, int row, int col, float inward_ref,
      float center_ground_z, bool has_inward_support) const;

}  // namespace groundgrid
