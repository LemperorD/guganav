/*
 * Derived from dcmlr/groundgrid (BSD-3-Clause)
 * Copyright 2023 Dahlem Center for Machine Learning and Robotics, Freie
 * Universität Berlin Copyright 2026 guganav contributors
 */

#pragma once

#include <Eigen/Core>

namespace groundgrid {

  struct GridCoord {
    int row{};
    int col{};
    bool is_valid{};
  };

  class RollingGridMap {
  public:
    static constexpr int MIN_GRID_SIZE = 7;
    static constexpr float INITIAL_GROUND_CONFIDENCE = 1.0e-6f;

    RollingGridMap() = default;
    RollingGridMap(double dimension, double resolution);

    void configure(double dimension, double resolution);
    void move(double target_x, double target_y, float default_ground_z);
    void resetPerFrameLayers();
    void resetAll();

    [[nodiscard]] bool isInitialized() const {
      return is_initialized_;
    }
    [[nodiscard]] int size() const {
      return size_;
    }
    [[nodiscard]] int centerIndex() const {
      return center_index_;
    }
    [[nodiscard]] double resolution() const {
      return resolution_;
    }
    [[nodiscard]] double centerX() const {
      return static_cast<double>(origin_cell_x_) * resolution_;
    }
    [[nodiscard]] double centerY() const {
      return static_cast<double>(origin_cell_y_) * resolution_;
    }

    [[nodiscard]] GridCoord worldToGrid(double world_x, double world_y) const;
    void gridToWorld(int row, int col, double& world_x, double& world_y) const;
    [[nodiscard]] bool isInsideIndex(int row, int col) const {
      return row >= 0 && row < size_ && col >= 0 && col < size_;
    }

    [[nodiscard]] Eigen::MatrixXf& ground() {
      return ground_;
    }
    [[nodiscard]] const Eigen::MatrixXf& ground() const {
      return ground_;
    }
    [[nodiscard]] Eigen::MatrixXf& groundPatch() {
      return ground_patch_;
    }
    [[nodiscard]] const Eigen::MatrixXf& groundPatch() const {
      return ground_patch_;
    }

    [[nodiscard]] Eigen::MatrixXf& points() {
      return points_;
    }
    [[nodiscard]] const Eigen::MatrixXf& points() const {
      return points_;
    }
    [[nodiscard]] Eigen::MatrixXf& pointsRaw() {
      return points_raw_;
    }
    [[nodiscard]] const Eigen::MatrixXf& pointsRaw() const {
      return points_raw_;
    }
    [[nodiscard]] Eigen::MatrixXf& groundCandidates() {
      return ground_candidates_;
    }
    [[nodiscard]] const Eigen::MatrixXf& groundCandidates() const {
      return ground_candidates_;
    }
    [[nodiscard]] Eigen::MatrixXf& meanVariance() {
      return mean_variance_;
    }
    [[nodiscard]] const Eigen::MatrixXf& meanVariance() const {
      return mean_variance_;
    }
    [[nodiscard]] Eigen::MatrixXf& m2() {
      return m2_;
    }
    [[nodiscard]] const Eigen::MatrixXf& m2() const {
      return m2_;
    }
    [[nodiscard]] Eigen::MatrixXf& variance() {
      return variance_;
    }
    [[nodiscard]] const Eigen::MatrixXf& variance() const {
      return variance_;
    }
    [[nodiscard]] Eigen::MatrixXf& minGroundHeight() {
      return min_ground_height_;
    }
    [[nodiscard]] const Eigen::MatrixXf& minGroundHeight() const {
      return min_ground_height_;
    }
    [[nodiscard]] Eigen::MatrixXf& maxGroundHeight() {
      return max_ground_height_;
    }
    [[nodiscard]] const Eigen::MatrixXf& maxGroundHeight() const {
      return max_ground_height_;
    }

  private:
    void initializeAt(int cell_x, int cell_y, float default_ground_z);
    void shiftLayer(Eigen::MatrixXf& layer, int delta_row, int delta_col,
                    float fill_value);

    int size_{};
    int center_index_{};
    double resolution_{0.15};
    int origin_cell_x_{};
    int origin_cell_y_{};
    bool is_initialized_{};

    Eigen::MatrixXf ground_;
    Eigen::MatrixXf ground_patch_;
    Eigen::MatrixXf points_;
    Eigen::MatrixXf points_raw_;
    Eigen::MatrixXf ground_candidates_;
    Eigen::MatrixXf mean_variance_;
    Eigen::MatrixXf m2_;
    Eigen::MatrixXf variance_;
    Eigen::MatrixXf min_ground_height_;
    Eigen::MatrixXf max_ground_height_;
    Eigen::MatrixXf scratch_layer_;
  };

}  // namespace groundgrid
