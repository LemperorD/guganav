/*
 * Copyright 2026 guganav contributors
 */

#include "groundgrid/obstacle_grid_filter.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <utility>

namespace groundgrid {

  namespace {

    constexpr double HALF_CELL = 0.5;
    constexpr double MIN_RESOLUTION = 1.0e-3;
    constexpr double MIN_RAY_LENGTH = 1.0e-4;
    constexpr double EPSILON_SQ = 1.0e-9;

  }  // namespace

  ObstacleGridFilter::ObstacleGridFilter(const ObstacleFilterConfig& config) {
    configure(config);
  }

  void ObstacleGridFilter::configure(const ObstacleFilterConfig& config) {
    config_ = config;
    resolution_ = std::max(config_.resolution, MIN_RESOLUTION);

    int cells = static_cast<int>(std::llround(config_.dimension / resolution_));
    cells = std::max(cells, MIN_GRID_SIZE);
    if (cells % 2 == 0) {
      cells += 1;
    }

    size_ = cells;
    center_index_ = (size_ - 1) / 2;
    allocateGrid();
    resetGrid();

    if (!static_map_raw_.empty()) {
      rebuildStaticWallMask();
    }
  }

  void ObstacleGridFilter::updateParameters(
      const ObstacleFilterConfig& config) {
    const bool geometry_changed =
        std::abs(config.dimension - config_.dimension) > 1.0e-6
        || std::abs(config.resolution - config_.resolution) > 1.0e-6;
    const bool mask_params_changed =
        std::abs(config.static_wall_band_m - config_.static_wall_band_m)
            > 1.0e-6
        || config.static_map_occupied_threshold
               != config_.static_map_occupied_threshold;
    const bool reenabled_log_odds = config.log_odds_enable
                                    && !config_.log_odds_enable;

    if (geometry_changed) {
      configure(config);
      return;
    }

    config_ = config;
    if (reenabled_log_odds) {
      resetGrid();
    }
    if (mask_params_changed && !static_map_raw_.empty()) {
      rebuildStaticWallMask();
    }
  }

  void ObstacleGridFilter::allocateGrid() {
    const size_t total = static_cast<size_t>(size_)
                         * static_cast<size_t>(size_);
    log_odds_.assign(total, 0.0f);
    occupied_.assign(total, 0);
    cell_z_.assign(total, 0.0f);
    hit_stamp_.assign(total, 0);
    clear_stamp_.assign(total, 0);

    scratch_float_.resize(total);
    scratch_u8_.resize(total);
    scratch_u32_.resize(total);
  }

  void ObstacleGridFilter::resetGrid() {
    std::fill(log_odds_.begin(), log_odds_.end(), 0.0f);
    std::fill(occupied_.begin(), occupied_.end(), static_cast<uint8_t>(0));
    std::fill(cell_z_.begin(), cell_z_.end(), 0.0f);
    std::fill(hit_stamp_.begin(), hit_stamp_.end(), static_cast<uint32_t>(0));
    std::fill(clear_stamp_.begin(), clear_stamp_.end(),
              static_cast<uint32_t>(0));
    origin_cell_x_ = 0;
    origin_cell_y_ = 0;
    is_initialized_ = false;
    frame_id_ = 0;
  }

  void ObstacleGridFilter::setStaticMap(uint32_t width, uint32_t height,
                                        double resolution, double origin_x,
                                        double origin_y, double origin_yaw,
                                        const std::vector<int8_t>& data) {
    const size_t expected = static_cast<size_t>(width)
                            * static_cast<size_t>(height);
    if (width == 0 || height == 0 || resolution < MIN_RESOLUTION
        || data.size() != expected) {
      clearStaticMap();
      return;
    }

    static_map_width_ = width;
    static_map_height_ = height;
    static_map_resolution_ = resolution;
    static_map_origin_x_ = origin_x;
    static_map_origin_y_ = origin_y;
    static_map_cos_neg_yaw_ = std::cos(-origin_yaw);
    static_map_sin_neg_yaw_ = std::sin(-origin_yaw);
    static_map_raw_ = data;
    rebuildStaticWallMask();
  }

  void ObstacleGridFilter::clearStaticMap() {
    static_map_width_ = 0;
    static_map_height_ = 0;
    static_map_resolution_ = 0.0;
    static_map_origin_x_ = 0.0;
    static_map_origin_y_ = 0.0;
    static_map_cos_neg_yaw_ = 1.0;
    static_map_sin_neg_yaw_ = 0.0;
    static_map_raw_.clear();
    static_wall_mask_.clear();
  }

  void ObstacleGridFilter::rebuildStaticWallMask() {
    const size_t total = static_cast<size_t>(static_map_width_)
                         * static_cast<size_t>(static_map_height_);
    static_wall_mask_.assign(total, 0);
    if (total == 0 || static_map_resolution_ < MIN_RESOLUTION) {
      return;
    }

    const double band_m = std::max(config_.static_wall_band_m, 0.0);
    const int radius_cells = static_cast<int>(
        std::ceil(band_m / static_map_resolution_));
    const double band_sq = band_m * band_m + EPSILON_SQ;

    std::vector<std::pair<int, int>> disk_offsets;
    disk_offsets.reserve(
        static_cast<size_t>((2 * radius_cells + 1) * (2 * radius_cells + 1)));
    for (int dr = -radius_cells; dr <= radius_cells; ++dr) {
      for (int dc = -radius_cells; dc <= radius_cells; ++dc) {
        const double dy = static_cast<double>(dr) * static_map_resolution_;
        const double dx = static_cast<double>(dc) * static_map_resolution_;
        if (dx * dx + dy * dy <= band_sq) {
          disk_offsets.emplace_back(dr, dc);
        }
      }
    }

    const int w = static_cast<int>(static_map_width_);
    const int h = static_cast<int>(static_map_height_);
    const int occ_thresh = config_.static_map_occupied_threshold;

    for (int row = 0; row < h; ++row) {
      const size_t row_offset = static_cast<size_t>(row)
                                * static_cast<size_t>(w);
      for (int col = 0; col < w; ++col) {
        if (static_cast<int>(
                static_map_raw_[row_offset + static_cast<size_t>(col)])
            < occ_thresh) {
          continue;
        }
        for (const auto& [dr, dc] : disk_offsets) {
          const int nr = row + dr;
          const int nc = col + dc;
          if (nr >= 0 && nr < h && nc >= 0 && nc < w) {
            static_wall_mask_[static_cast<size_t>(nr) * static_cast<size_t>(w)
                              + static_cast<size_t>(nc)] = 1;
          }
        }
      }
    }
  }

  bool ObstacleGridFilter::isInsideStaticWallMask(
      double odom_x, double odom_y, const Transform2D& map_from_odom) const {
    if (!hasStaticMap() || !map_from_odom.is_valid) {
      return false;
    }

    double map_x{};
    double map_y{};
    map_from_odom.apply(odom_x, odom_y, map_x, map_y);

    const double dx = map_x - static_map_origin_x_;
    const double dy = map_y - static_map_origin_y_;
    const double local_x = static_map_cos_neg_yaw_ * dx
                           - static_map_sin_neg_yaw_ * dy;
    const double local_y = static_map_sin_neg_yaw_ * dx
                           + static_map_cos_neg_yaw_ * dy;

    const int col = static_cast<int>(
        std::floor(local_x / static_map_resolution_));
    const int row = static_cast<int>(
        std::floor(local_y / static_map_resolution_));
    if (col < 0 || row < 0 || col >= static_cast<int>(static_map_width_)
        || row >= static_cast<int>(static_map_height_)) {
      return false;
    }

    const size_t idx = static_cast<size_t>(row)
                           * static_cast<size_t>(static_map_width_)
                       + static_cast<size_t>(col);
    return static_wall_mask_[idx] != 0;
  }

  ObstacleGridCoord ObstacleGridFilter::worldToGrid(double world_x,
                                                    double world_y) const {
    const double center_x = centerX();
    const double center_y = centerY();
    const double half_cell = HALF_CELL * resolution_;

    ObstacleGridCoord coord{};
    coord.col = static_cast<int>(
                    std::floor((world_x - center_x + half_cell) / resolution_))
                + center_index_;
    coord.row = static_cast<int>(
                    std::floor((world_y - center_y + half_cell) / resolution_))
                + center_index_;
    coord.is_valid = isInsideIndex(coord.row, coord.col);
    return coord;
  }

  void ObstacleGridFilter::gridToWorld(int row, int col, double& world_x,
                                       double& world_y) const {
    world_x = centerX()
              + static_cast<double>(col - center_index_) * resolution_;
    world_y = centerY()
              + static_cast<double>(row - center_index_) * resolution_;
  }

  template <typename T>
  void ObstacleGridFilter::shiftLayer(std::vector<T>& layer,
                                      std::vector<T>& scratch, int delta_row,
                                      int delta_col, T fill_value) {
    std::fill(scratch.begin(), scratch.end(), fill_value);

    const int copy_rows = size_ - std::abs(delta_row);
    const int copy_cols = size_ - std::abs(delta_col);
    const int src_row = delta_row > 0 ? delta_row : 0;
    const int dst_row = delta_row > 0 ? 0 : -delta_row;
    const int src_col = delta_col > 0 ? delta_col : 0;
    const int dst_col = delta_col > 0 ? 0 : -delta_col;

    const size_t row_bytes = static_cast<size_t>(copy_cols) * sizeof(T);
    const size_t stride = static_cast<size_t>(size_);
    for (int r = 0; r < copy_rows; ++r) {
      const size_t src_idx = static_cast<size_t>(src_row + r) * stride
                             + static_cast<size_t>(src_col);
      const size_t dst_idx = static_cast<size_t>(dst_row + r) * stride
                             + static_cast<size_t>(dst_col);
      std::memcpy(&scratch[dst_idx], &layer[src_idx], row_bytes);
    }
    layer.swap(scratch);
  }

  void ObstacleGridFilter::move(double target_x, double target_y) {
    const int target_cell_x = static_cast<int>(
        std::llround(target_x / resolution_));
    const int target_cell_y = static_cast<int>(
        std::llround(target_y / resolution_));

    if (!is_initialized_) {
      origin_cell_x_ = target_cell_x;
      origin_cell_y_ = target_cell_y;
      is_initialized_ = true;
      return;
    }

    const int delta_col = target_cell_x - origin_cell_x_;
    const int delta_row = target_cell_y - origin_cell_y_;
    if (delta_col == 0 && delta_row == 0) {
      return;
    }

    if (std::abs(delta_col) >= size_ || std::abs(delta_row) >= size_) {
      resetGrid();
      origin_cell_x_ = target_cell_x;
      origin_cell_y_ = target_cell_y;
      is_initialized_ = true;
      return;
    }

    shiftLayer(log_odds_, scratch_float_, delta_row, delta_col, 0.0f);
    shiftLayer(occupied_, scratch_u8_, delta_row, delta_col,
               static_cast<uint8_t>(0));
    shiftLayer(cell_z_, scratch_float_, delta_row, delta_col, 0.0f);
    shiftLayer(hit_stamp_, scratch_u32_, delta_row, delta_col,
               static_cast<uint32_t>(0));
    shiftLayer(clear_stamp_, scratch_u32_, delta_row, delta_col,
               static_cast<uint32_t>(0));

    origin_cell_x_ = target_cell_x;
    origin_cell_y_ = target_cell_y;
  }

  bool ObstacleGridFilter::hasSameFrameHitNeighbor(int row, int col) const {
    const size_t stride = static_cast<size_t>(size_);
    if (row > 0
        && hit_stamp_[static_cast<size_t>(row - 1) * stride
                      + static_cast<size_t>(col)]
               == frame_id_) {
      return true;
    }
    if (row + 1 < size_
        && hit_stamp_[static_cast<size_t>(row + 1) * stride
                      + static_cast<size_t>(col)]
               == frame_id_) {
      return true;
    }
    if (col > 0
        && hit_stamp_[static_cast<size_t>(row) * stride
                      + static_cast<size_t>(col - 1)]
               == frame_id_) {
      return true;
    }
    if (col + 1 < size_
        && hit_stamp_[static_cast<size_t>(row) * stride
                      + static_cast<size_t>(col + 1)]
               == frame_id_) {
      return true;
    }
    return false;
  }

  void ObstacleGridFilter::clearRay(int start_row, int start_col, int end_row,
                                    int end_col) {
    int x0 = start_col;
    int y0 = start_row;
    const int x1 = end_col;
    const int y1 = end_row;

    const int dx = std::abs(x1 - x0);
    const int dy = -std::abs(y1 - y0);
    const int sx = x0 < x1 ? 1 : -1;
    const int sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;

    const size_t stride = static_cast<size_t>(size_);

    while (true) {
      if (!isInsideIndex(y0, x0)) {
        break;
      }

      const size_t idx = static_cast<size_t>(y0) * stride
                         + static_cast<size_t>(x0);
      if (clear_stamp_[idx] != frame_id_ && hit_stamp_[idx] != frame_id_
          && (!config_.protect_hit_neighbors
              || !hasSameFrameHitNeighbor(y0, x0))) {
        clear_stamp_[idx] = frame_id_;
        log_odds_[idx] = std::max(log_odds_[idx] - config_.log_odds_miss,
                                  config_.log_odds_min);
        if (log_odds_[idx] <= config_.log_odds_free_threshold) {
          occupied_[idx] = 0;
        }
      }

      if (x0 == x1 && y0 == y1) {
        break;
      }
      const int e2 = 2 * err;
      if (e2 >= dy) {
        err += dy;
        x0 += sx;
      }
      if (e2 <= dx) {
        err += dx;
        y0 += sy;
      }
    }
  }

  void ObstacleGridFilter::update(
      const pcl::PointCloud<pcl::PointXYZI>& raw_obstacles,
      const pcl::PointCloud<pcl::PointXYZI>& return_rays,
      const guga_common::Point3d& sensor_origin,
      const Transform2D& map_from_odom, bool static_wall_active,
      pcl::PointCloud<pcl::PointXYZI>& filtered_obstacles,
      pcl::PointCloud<pcl::PointXYZI>* masked_wall_cloud) {
    filtered_obstacles.clear();
    if (masked_wall_cloud != nullptr) {
      masked_wall_cloud->clear();
    }

    const bool apply_wall_mask = config_.static_wall_mask_enable
                                 && static_wall_active && hasStaticMap()
                                 && map_from_odom.is_valid;

    // Mode 0 / Card B only: no temporal Log-Odds grid.
    if (!config_.log_odds_enable) {
      if (!apply_wall_mask) {
        filtered_obstacles = raw_obstacles;
        return;
      }

      filtered_obstacles.reserve(raw_obstacles.size());
      if (masked_wall_cloud != nullptr) {
        masked_wall_cloud->reserve(raw_obstacles.size());
      }
      for (const auto& pt : raw_obstacles.points) {
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y)
            || !std::isfinite(pt.z)) {
          continue;
        }
        if (isInsideStaticWallMask(static_cast<double>(pt.x),
                                   static_cast<double>(pt.y), map_from_odom)) {
          if (masked_wall_cloud != nullptr) {
            masked_wall_cloud->push_back(pt);
          }
          continue;
        }
        filtered_obstacles.push_back(pt);
      }
      filtered_obstacles.width = static_cast<uint32_t>(
          filtered_obstacles.size());
      filtered_obstacles.height = 1;
      filtered_obstacles.is_dense = true;
      if (masked_wall_cloud != nullptr) {
        masked_wall_cloud->width = static_cast<uint32_t>(
            masked_wall_cloud->size());
        masked_wall_cloud->height = 1;
        masked_wall_cloud->is_dense = true;
      }
      return;
    }

    // Card A (+ optional Card B) on 5 cm rolling Log-Odds grid.
    if (size_ < MIN_GRID_SIZE) {
      configure(config_);
    }
    move(sensor_origin.x, sensor_origin.y);

    ++frame_id_;
    if (frame_id_ == 0) {
      std::fill(hit_stamp_.begin(), hit_stamp_.end(), static_cast<uint32_t>(0));
      std::fill(clear_stamp_.begin(), clear_stamp_.end(),
                static_cast<uint32_t>(0));
      frame_id_ = 1;
    }

    const size_t stride = static_cast<size_t>(size_);

    // Step 1: Frame-normalized marking pass (Card B filters marking only).
    for (const auto& pt : raw_obstacles.points) {
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y)
          || !std::isfinite(pt.z)) {
        continue;
      }
      if (apply_wall_mask
          && isInsideStaticWallMask(static_cast<double>(pt.x),
                                    static_cast<double>(pt.y), map_from_odom)) {
        if (masked_wall_cloud != nullptr) {
          masked_wall_cloud->push_back(pt);
        }
        continue;
      }

      const ObstacleGridCoord coord = worldToGrid(static_cast<double>(pt.x),
                                                  static_cast<double>(pt.y));
      if (!coord.is_valid) {
        continue;
      }

      const size_t idx = static_cast<size_t>(coord.row) * stride
                         + static_cast<size_t>(coord.col);
      if (hit_stamp_[idx] != frame_id_) {
        hit_stamp_[idx] = frame_id_;
        cell_z_[idx] = pt.z;
        log_odds_[idx] = std::min(log_odds_[idx] + config_.log_odds_hit,
                                  config_.log_odds_max);
        if (log_odds_[idx] >= config_.log_odds_occ_threshold) {
          occupied_[idx] = 1;
        }
      } else {
        cell_z_[idx] = std::max(cell_z_[idx], pt.z);
      }
    }

    // Step 2: Frame-normalized raytrace clearing with endpoint margin.
    // Clearing rays are NEVER masked by Card B so freed corridor space clears.
    const ObstacleGridCoord start_coord = worldToGrid(sensor_origin.x,
                                                      sensor_origin.y);
    if (start_coord.is_valid) {
      const double max_range = std::max(config_.raytrace_max_range, 0.0);
      const double margin = std::max(config_.raytrace_endpoint_margin, 0.0);

      for (const auto& ray_pt : return_rays.points) {
        if (!std::isfinite(ray_pt.x) || !std::isfinite(ray_pt.y)) {
          continue;
        }
        const double dx = static_cast<double>(ray_pt.x) - sensor_origin.x;
        const double dy = static_cast<double>(ray_pt.y) - sensor_origin.y;
        const double dist = std::hypot(dx, dy);
        if (dist < MIN_RAY_LENGTH) {
          continue;
        }

        const double clear_dist = std::min(dist - margin, max_range);
        if (clear_dist <= MIN_RAY_LENGTH) {
          continue;
        }

        const double scale = clear_dist / dist;
        const double end_x = sensor_origin.x + dx * scale;
        const double end_y = sensor_origin.y + dy * scale;
        const ObstacleGridCoord end_coord = worldToGrid(end_x, end_y);
        clearRay(start_coord.row, start_coord.col, end_coord.row,
                 end_coord.col);
      }
    }

    // Step 3: Purge legacy static-wall cells on INITIAL->FINE and emit cloud.
    for (int row = 0; row < size_; ++row) {
      const size_t row_offset = static_cast<size_t>(row) * stride;
      for (int col = 0; col < size_; ++col) {
        const size_t idx = row_offset + static_cast<size_t>(col);
        if (occupied_[idx] == 0 && log_odds_[idx] <= 0.0f) {
          continue;
        }

        double wx{};
        double wy{};
        gridToWorld(row, col, wx, wy);

        if (apply_wall_mask && isInsideStaticWallMask(wx, wy, map_from_odom)) {
          log_odds_[idx] = 0.0f;
          occupied_[idx] = 0;
          continue;
        }

        if (occupied_[idx] != 0) {
          pcl::PointXYZI out_pt{};
          out_pt.x = static_cast<float>(wx);
          out_pt.y = static_cast<float>(wy);
          out_pt.z = cell_z_[idx];
          out_pt.intensity = 1.0f / (1.0f + std::exp(-log_odds_[idx]));
          filtered_obstacles.push_back(out_pt);
        }
      }
    }

    filtered_obstacles.width = static_cast<uint32_t>(filtered_obstacles.size());
    filtered_obstacles.height = 1;
    filtered_obstacles.is_dense = true;

    if (masked_wall_cloud != nullptr) {
      masked_wall_cloud->width = static_cast<uint32_t>(
          masked_wall_cloud->size());
      masked_wall_cloud->height = 1;
      masked_wall_cloud->is_dense = true;
    }
  }

}  // namespace groundgrid
