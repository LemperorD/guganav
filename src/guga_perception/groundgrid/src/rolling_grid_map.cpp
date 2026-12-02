/*
 * Derived from dcmlr/groundgrid (BSD-3-Clause)
 * Copyright 2023 Dahlem Center for Machine Learning and Robotics, Freie
 * Universität Berlin Copyright 2026 guganav contributors
 */

#include "groundgrid/rolling_grid_map.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace groundgrid {

  namespace {

    constexpr double HALF_CELL = 0.5;
    constexpr double MIN_RESOLUTION = 1.0e-3;

  }  // namespace

  RollingGridMap::RollingGridMap(double dimension, double resolution) {
    configure(dimension, resolution);
  }

  void RollingGridMap::configure(double dimension, double resolution) {
    resolution_ = std::max(resolution, MIN_RESOLUTION);
    int cells = static_cast<int>(std::llround(dimension / resolution_));
    cells = std::max(cells, MIN_GRID_SIZE);
    if (cells % 2 == 0) {
      cells += 1;
    }

    size_ = cells;
    center_index_ = (size_ - 1) / 2;
    origin_cell_x_ = 0;
    origin_cell_y_ = 0;
    is_initialized_ = false;

    ground_.resize(size_, size_);
    ground_patch_.resize(size_, size_);
    points_.resize(size_, size_);
    points_raw_.resize(size_, size_);
    ground_candidates_.resize(size_, size_);
    mean_variance_.resize(size_, size_);
    m2_.resize(size_, size_);
    variance_.resize(size_, size_);
    min_ground_height_.resize(size_, size_);
    max_ground_height_.resize(size_, size_);
    scratch_layer_.resize(size_, size_);

    resetPerFrameLayers();
  }

  void RollingGridMap::resetAll() {
    is_initialized_ = false;
    origin_cell_x_ = 0;
    origin_cell_y_ = 0;
    resetPerFrameLayers();
  }

  void RollingGridMap::initializeAt(int cell_x, int cell_y,
                                    float default_ground_z) {
    origin_cell_x_ = cell_x;
    origin_cell_y_ = cell_y;
    ground_.setConstant(default_ground_z);
    ground_patch_.setConstant(INITIAL_GROUND_CONFIDENCE);
    resetPerFrameLayers();
    is_initialized_ = true;
  }

  void RollingGridMap::move(double target_x, double target_y,
                            float default_ground_z) {
    const int target_cell_x = static_cast<int>(
        std::llround(target_x / resolution_));
    const int target_cell_y = static_cast<int>(
        std::llround(target_y / resolution_));

    if (!is_initialized_) {
      initializeAt(target_cell_x, target_cell_y, default_ground_z);
      return;
    }

    const int delta_col = target_cell_x - origin_cell_x_;
    const int delta_row = target_cell_y - origin_cell_y_;
    if (delta_col == 0 && delta_row == 0) {
      return;
    }

    if (std::abs(delta_col) >= size_ || std::abs(delta_row) >= size_) {
      initializeAt(target_cell_x, target_cell_y, default_ground_z);
      return;
    }

    shiftLayer(ground_, delta_row, delta_col, default_ground_z);
    shiftLayer(ground_patch_, delta_row, delta_col, 0.0f);

    origin_cell_x_ = target_cell_x;
    origin_cell_y_ = target_cell_y;
  }

  void RollingGridMap::shiftLayer(Eigen::MatrixXf& layer, int delta_row,
                                  int delta_col, float fill_value) {
    scratch_layer_.setConstant(fill_value);

    const int copy_rows = size_ - std::abs(delta_row);
    const int copy_cols = size_ - std::abs(delta_col);
    const int src_row = delta_row > 0 ? delta_row : 0;
    const int dst_row = delta_row > 0 ? 0 : -delta_row;
    const int src_col = delta_col > 0 ? delta_col : 0;
    const int dst_col = delta_col > 0 ? 0 : -delta_col;

    scratch_layer_.block(dst_row, dst_col, copy_rows, copy_cols) = layer.block(
        src_row, src_col, copy_rows, copy_cols);
    layer.swap(scratch_layer_);
  }

  void RollingGridMap::resetPerFrameLayers() {
    points_.setZero();
    points_raw_.setZero();
    ground_candidates_.setZero();
    mean_variance_.setZero();
    m2_.setZero();
    variance_.setZero();
    min_ground_height_.setConstant(std::numeric_limits<float>::max());
    max_ground_height_.setConstant(std::numeric_limits<float>::lowest());
  }

  GridCoord RollingGridMap::worldToGrid(double world_x, double world_y) const {
    const double center_x = centerX();
    const double center_y = centerY();
    const double half_cell = HALF_CELL * resolution_;

    GridCoord coord{};
    coord.col = static_cast<int>(
                    std::floor((world_x - center_x + half_cell) / resolution_))
                + center_index_;
    coord.row = static_cast<int>(
                    std::floor((world_y - center_y + half_cell) / resolution_))
                + center_index_;
    coord.is_valid = isInsideIndex(coord.row, coord.col);
    return coord;
  }

  void RollingGridMap::gridToWorld(int row, int col, double& world_x,
                                   double& world_y) const {
    world_x = centerX()
              + static_cast<double>(col - center_index_) * resolution_;
    world_y = centerY()
              + static_cast<double>(row - center_index_) * resolution_;
  }

}  // namespace groundgrid
