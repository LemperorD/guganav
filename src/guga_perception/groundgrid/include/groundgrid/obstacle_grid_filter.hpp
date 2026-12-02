/*
 * Copyright 2026 guganav contributors
 */

#pragma once

#include "geometry.hpp"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <cstdint>
#include <vector>

namespace groundgrid {

  struct ObstacleFilterConfig {
    bool log_odds_enable{false};
    bool static_wall_mask_enable{false};

    double dimension{12.0};
    double resolution{0.05};

    float log_odds_hit{1.2f};
    float log_odds_miss{0.85f};
    float log_odds_min{-2.5f};
    float log_odds_max{4.0f};
    float log_odds_occ_threshold{2.0f};
    float log_odds_free_threshold{-0.8f};

    double raytrace_max_range{5.5};
    double raytrace_endpoint_margin{0.12};
    bool protect_hit_neighbors{true};

    double static_wall_band_m{0.06};
    int static_map_occupied_threshold{65};
  };

  struct Transform2D {
    double tx{};
    double ty{};
    double cos_yaw{1.0};
    double sin_yaw{};
    bool is_valid{};

    void apply(double x, double y, double& out_x, double& out_y) const {
      out_x = cos_yaw * x - sin_yaw * y + tx;
      out_y = sin_yaw * x + cos_yaw * y + ty;
    }
  };

  struct ObstacleGridCoord {
    int row{};
    int col{};
    bool is_valid{};
  };

  class ObstacleGridFilter {
  public:
    static constexpr int MIN_GRID_SIZE = 7;

    ObstacleGridFilter() = default;
    explicit ObstacleGridFilter(const ObstacleFilterConfig& config);

    void configure(const ObstacleFilterConfig& config);
    void updateParameters(const ObstacleFilterConfig& config);
    void resetGrid();

    void setStaticMap(uint32_t width, uint32_t height, double resolution,
                      double origin_x, double origin_y, double origin_yaw,
                      const std::vector<int8_t>& data);
    void clearStaticMap();

    void update(const pcl::PointCloud<pcl::PointXYZI>& raw_obstacles,
                const pcl::PointCloud<pcl::PointXYZI>& return_rays,
                const guga_common::Point3d& sensor_origin,
                const Transform2D& map_from_odom, bool static_wall_active,
                pcl::PointCloud<pcl::PointXYZI>& filtered_obstacles,
                pcl::PointCloud<pcl::PointXYZI>* masked_wall_cloud = nullptr);

    [[nodiscard]] bool isInsideStaticWallMask(
        double odom_x, double odom_y, const Transform2D& map_from_odom) const;

    [[nodiscard]] ObstacleGridCoord worldToGrid(double world_x,
                                                double world_y) const;
    void gridToWorld(int row, int col, double& world_x, double& world_y) const;
    [[nodiscard]] bool isInsideIndex(int row, int col) const {
      return row >= 0 && row < size_ && col >= 0 && col < size_;
    }

    [[nodiscard]] bool isInitialized() const {
      return is_initialized_;
    }
    [[nodiscard]] bool hasStaticMap() const {
      return static_map_width_ > 0 && static_map_height_ > 0
             && static_wall_mask_.size()
                    == static_cast<size_t>(static_map_width_)
                           * static_cast<size_t>(static_map_height_);
    }
    [[nodiscard]] int size() const {
      return size_;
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
    [[nodiscard]] const ObstacleFilterConfig& config() const {
      return config_;
    }
    [[nodiscard]] const std::vector<float>& logOdds() const {
      return log_odds_;
    }
    [[nodiscard]] const std::vector<uint8_t>& occupied() const {
      return occupied_;
    }
    [[nodiscard]] const std::vector<uint8_t>& staticWallMask() const {
      return static_wall_mask_;
    }

  private:
    void allocateGrid();
    void move(double target_x, double target_y);
    void rebuildStaticWallMask();
    void clearRay(int start_row, int start_col, int end_row, int end_col);
    [[nodiscard]] bool hasSameFrameHitNeighbor(int row, int col) const;

    template <typename T>
    void shiftLayer(std::vector<T>& layer, std::vector<T>& scratch,
                    int delta_row, int delta_col, T fill_value);

    ObstacleFilterConfig config_{};
    double resolution_{0.05};
    int size_{};
    int center_index_{};
    int origin_cell_x_{};
    int origin_cell_y_{};
    bool is_initialized_{};
    uint32_t frame_id_{};

    std::vector<float> log_odds_;
    std::vector<uint8_t> occupied_;
    std::vector<float> cell_z_;
    std::vector<uint32_t> hit_stamp_;
    std::vector<uint32_t> clear_stamp_;

    std::vector<float> scratch_float_;
    std::vector<uint8_t> scratch_u8_;
    std::vector<uint32_t> scratch_u32_;

    uint32_t static_map_width_{};
    uint32_t static_map_height_{};
    double static_map_resolution_{};
    double static_map_origin_x_{};
    double static_map_origin_y_{};
    double static_map_cos_neg_yaw_{1.0};
    double static_map_sin_neg_yaw_{};
    std::vector<int8_t> static_map_raw_;
    std::vector<uint8_t> static_wall_mask_;
  };

}  // namespace groundgrid
