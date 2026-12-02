/*
 * Derived from dcmlr/groundgrid (BSD-3-Clause)
 * Copyright 2023 Dahlem Center for Machine Learning and Robotics, Freie
 * Universität Berlin Copyright 2026 guganav contributors
 */

#pragma once

#include "geometry.hpp"
#include "groundgrid/config.hpp"
#include "groundgrid/rolling_grid_map.hpp"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <utility>
#include <vector>

namespace groundgrid {

  struct IndexedPoint {
    size_t point_index{};
    int row{};
    int col{};
  };

  class GroundSegmentation {
  public:
    explicit GroundSegmentation(const GroundGridConfig& config);

    void init(int grid_size, double resolution);
    void updateConfig(const GroundGridConfig& config);

    void estimateGround(const pcl::PointCloud<pcl::PointXYZI>& cloud,
                        const guga_common::Point3d& lidar_position,
                        RollingGridMap& map);

    void estimateGroundWithAnchor(const pcl::PointCloud<pcl::PointXYZI>& cloud,
                                  const guga_common::Point3d& lidar_position,
                                  float center_ground_z, RollingGridMap& map);

    void segmentCloud(
        const pcl::PointCloud<pcl::PointXYZI>& cloud,
        const guga_common::Point3d& lidar_position, const RollingGridMap& map,
        pcl::PointCloud<pcl::PointXYZI>& obstacle_cloud,
        pcl::PointCloud<pcl::PointXYZI>& ground_cloud,
        pcl::PointCloud<pcl::PointXYZI>* vis_obstacle_cloud = nullptr) const;

    void process(const pcl::PointCloud<pcl::PointXYZI>& estimation_cloud,
                 const pcl::PointCloud<pcl::PointXYZI>& segmentation_cloud,
                 const guga_common::Point3d& lidar_position,
                 RollingGridMap& map,
                 pcl::PointCloud<pcl::PointXYZI>& obstacle_cloud,
                 pcl::PointCloud<pcl::PointXYZI>& ground_cloud);

    void processWithAnchor(
        const pcl::PointCloud<pcl::PointXYZI>& estimation_cloud,
        const pcl::PointCloud<pcl::PointXYZI>& segmentation_cloud,
        const guga_common::Point3d& lidar_position, float center_ground_z,
        RollingGridMap& map, pcl::PointCloud<pcl::PointXYZI>& obstacle_cloud,
        pcl::PointCloud<pcl::PointXYZI>& ground_cloud,
        pcl::PointCloud<pcl::PointXYZI>* vis_obstacle_cloud = nullptr);

    [[nodiscard]] size_t lastOutlierCount() const {
      return last_outlier_count_;
    }

  private:
    void insertCloud(const pcl::PointCloud<pcl::PointXYZI>& cloud,
                     const guga_common::Point3d& lidar_position,
                     RollingGridMap& map);
    [[nodiscard]] bool isOccludedOutlier(
        const pcl::PointXYZI& point, const guga_common::Point3d& lidar_position,
        const RollingGridMap& map) const;

    void detectAndInterpolateGround(RollingGridMap& map,
                                    float center_ground_z) const;
    [[nodiscard]] float computeInwardGroundRef(
        const RollingGridMap& map, const Eigen::MatrixXi& observed_ground,
        int row, int col, int radius, bool& has_inward_support) const;
    template <int PATCH_SIZE>
    bool detectGroundPatch(RollingGridMap& map, int row, int col,
                           float inward_ref, float center_ground_z,
                           bool has_inward_support) const;
    void interpolateCell(RollingGridMap& map, int row, int col) const;

    [[nodiscard]] double computePointTolerance(double horizontal_distance,
                                               float cell_variance) const;

    GroundGridConfig config_;
    Eigen::MatrixXf expected_points_;
    int expected_grid_size_{};
    size_t last_outlier_count_{};
  };

}  // namespace groundgrid
