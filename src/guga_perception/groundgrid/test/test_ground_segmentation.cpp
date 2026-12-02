#include "groundgrid/ground_segmentation.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <iostream>

namespace groundgrid {
  namespace {

    pcl::PointCloud<pcl::PointXYZI> makeFlatGround(double min_xy, double max_xy,
                                                   double step,
                                                   double z_height) {
      pcl::PointCloud<pcl::PointXYZI> cloud;
      for (double x = min_xy; x <= max_xy; x += step) {
        for (double y = min_xy; y <= max_xy; y += step) {
          pcl::PointXYZI pt{};
          pt.x = static_cast<float>(x);
          pt.y = static_cast<float>(y);
          pt.z = static_cast<float>(z_height);
          cloud.push_back(pt);
        }
      }
      return cloud;
    }

    pcl::PointCloud<pcl::PointXYZI> makeSlopedGround(double min_xy,
                                                     double max_xy, double step,
                                                     double slope_rad) {
      pcl::PointCloud<pcl::PointXYZI> cloud;
      const double tan_slope = std::tan(slope_rad);
      for (double x = min_xy; x <= max_xy; x += step) {
        for (double y = min_xy; y <= max_xy; y += step) {
          pcl::PointXYZI pt{};
          pt.x = static_cast<float>(x);
          pt.y = static_cast<float>(y);
          pt.z = static_cast<float>(x * tan_slope);
          cloud.push_back(pt);
        }
      }
      return cloud;
    }

    void addBoxObstacle(pcl::PointCloud<pcl::PointXYZI>& cloud, double x_min,
                        double x_max, double y_min, double y_max, double z_min,
                        double z_max, double step) {
      for (double x = x_min; x <= x_max; x += step) {
        for (double y = y_min; y <= y_max; y += step) {
          for (double z = z_min; z <= z_max; z += step) {
            pcl::PointXYZI pt{};
            pt.x = static_cast<float>(x);
            pt.y = static_cast<float>(y);
            pt.z = static_cast<float>(z);
            cloud.push_back(pt);
          }
        }
      }
    }

    TEST(GroundSegmentationTest, SeparatesFlatGroundAndLowObstacle) {
      GroundGridConfig config{};
      config.dimension = 10.0;
      config.resolution = 0.15;
      config.min_distance = 0.3;

      RollingGridMap map(config.dimension, config.resolution);
      GroundSegmentation seg(config);
      const guga_common::Point3d lidar{0.0, 0.0,
                                       config.lidar_height_above_ground};

      auto cloud = makeFlatGround(-4.0, 4.0, 0.05, 0.0);
      addBoxObstacle(cloud, 1.5, 1.8, -0.3, 0.3, 0.08, 0.35, 0.04);

      pcl::PointCloud<pcl::PointXYZI> obstacles;
      pcl::PointCloud<pcl::PointXYZI> ground;
      for (int iter = 0; iter < 3; ++iter) {
        seg.process(cloud, cloud, lidar, map, obstacles, ground);
      }

      ASSERT_FALSE(obstacles.empty());
      ASSERT_FALSE(ground.empty());

      size_t ground_false_positives{};
      for (const auto& pt : obstacles.points) {
        if (pt.z < 0.05f) {
          ++ground_false_positives;
        }
      }
      EXPECT_EQ(ground_false_positives, 0u);

      size_t detected_box_points{};
      for (const auto& pt : obstacles.points) {
        if (pt.x >= 1.45f && pt.x <= 1.85f && pt.z >= 0.11f) {
          ++detected_box_points;
          EXPECT_NEAR(pt.intensity, pt.z, 0.05f);
        }
      }
      EXPECT_GT(detected_box_points, 20u);
    }

    TEST(GroundSegmentationTest,
         HandlesFifteenDegreeUpAndDownSlopeIncludingNegativeZ) {
      GroundGridConfig config{};
      config.dimension = 10.0;
      config.resolution = 0.15;
      config.min_distance = 0.3;

      RollingGridMap map(config.dimension, config.resolution);
      GroundSegmentation seg(config);
      const double slope_rad = 15.0 * M_PI / 180.0;
      const double tan_slope = std::tan(slope_rad);
      const guga_common::Point3d lidar{0.0, 0.0,
                                       config.lidar_height_above_ground};

      auto slope_only = makeSlopedGround(-3.5, 3.5, 0.05, slope_rad);
      auto cloud = slope_only;

      // Place a 0.25 m tall obstacle on the downhill (negative z) region.
      const double obs_x = -2.0;
      const double obs_ground_z = obs_x * tan_slope;
      addBoxObstacle(cloud, obs_x - 0.15, obs_x + 0.15, -0.2, 0.2,
                     obs_ground_z + 0.12, obs_ground_z + 0.35, 0.04);

      pcl::PointCloud<pcl::PointXYZI> obstacles;
      pcl::PointCloud<pcl::PointXYZI> ground;
      for (int iter = 0; iter < 5; ++iter) {
        seg.process(cloud, cloud, lidar, map, obstacles, ground);
      }

      size_t false_slope_obstacles{};
      size_t downhill_obstacle_hits{};
      for (const auto& pt : obstacles.points) {
        const double expected_z = static_cast<double>(pt.x) * tan_slope;
        const double rel_h = static_cast<double>(pt.z) - expected_z;
        if (rel_h < 0.05) {
          ++false_slope_obstacles;
        }
        if (pt.x < -1.7f && pt.x > -2.3f && rel_h > 0.10) {
          ++downhill_obstacle_hits;
        }
      }

      EXPECT_EQ(false_slope_obstacles, 0u);
      EXPECT_GT(downhill_obstacle_hits, 10u);
    }

    TEST(GroundSegmentationTest, IsolatesVerticalWallNextToSlope) {
      GroundGridConfig config{};
      config.dimension = 10.0;
      config.resolution = 0.15;
      config.min_distance = 0.3;

      RollingGridMap map(config.dimension, config.resolution);
      GroundSegmentation seg(config);
      const double slope_rad = 15.0 * M_PI / 180.0;
      const double tan_slope = std::tan(slope_rad);
      const guga_common::Point3d lidar{0.0, 0.0,
                                       config.lidar_height_above_ground};

      auto cloud = makeSlopedGround(-3.0, 3.0, 0.05, slope_rad);
      // Add vertical wall along y = 0.45 m (simulating narrow corridor wall
      // beside slope).
      for (double x = -2.5; x <= 2.5; x += 0.05) {
        const double base_z = x * tan_slope;
        for (double h = 0.08; h <= 0.55; h += 0.05) {
          pcl::PointXYZI pt{};
          pt.x = static_cast<float>(x);
          pt.y = 0.45f;
          pt.z = static_cast<float>(base_z + h);
          cloud.push_back(pt);
        }
      }

      pcl::PointCloud<pcl::PointXYZI> obstacles;
      pcl::PointCloud<pcl::PointXYZI> ground;
      for (int iter = 0; iter < 5; ++iter) {
        seg.process(cloud, cloud, lidar, map, obstacles, ground);
      }

      size_t wall_hits{};
      size_t center_lane_false_hits{};
      for (const auto& pt : obstacles.points) {
        if (std::abs(pt.y - 0.45f) < 0.02f) {
          ++wall_hits;
        }
        if (std::abs(pt.y) < 0.25f) {
          ++center_lane_false_hits;
        }
      }
      EXPECT_GT(wall_hits, 200u);
      EXPECT_EQ(center_lane_false_hits, 0u);
    }

    TEST(GroundSegmentationTest,
         FiltersOccludedSubgroundOutliersAndCeilingPoints) {
      GroundGridConfig config{};
      config.dimension = 10.0;
      config.resolution = 0.15;
      config.min_distance = 0.3;
      config.ceiling_clearance = 0.62;

      RollingGridMap map(config.dimension, config.resolution);
      GroundSegmentation seg(config);
      const guga_common::Point3d lidar{0.0, 0.0,
                                       config.lidar_height_above_ground};

      auto clean_ground = makeFlatGround(-4.0, 4.0, 0.05, 0.0);
      pcl::PointCloud<pcl::PointXYZI> obstacles;
      pcl::PointCloud<pcl::PointXYZI> ground;
      for (int iter = 0; iter < 4; ++iter) {
        seg.process(clean_ground, clean_ground, lidar, map, obstacles, ground);
      }

      auto with_artifacts = clean_ground;
      // Add occluded penetration outliers far below established ground.
      for (int k = 0; k < 10; ++k) {
        pcl::PointXYZI outlier{};
        outlier.x = 2.5f + 0.02f * static_cast<float>(k);
        outlier.y = 0.0f;
        outlier.z = -0.6f;
        with_artifacts.push_back(outlier);
      }
      // Add overhead ceiling points above ceiling_clearance (0.62 m).
      addBoxObstacle(with_artifacts, 1.0, 2.0, -0.5, 0.5, 0.80, 1.0, 0.08);

      seg.process(with_artifacts, with_artifacts, lidar, map, obstacles,
                  ground);

      EXPECT_GT(seg.lastOutlierCount(), 0u);
      const GridCoord outlier_cell = map.worldToGrid(2.5, 0.0);
      ASSERT_TRUE(outlier_cell.is_valid);
      EXPECT_NEAR(map.ground()(outlier_cell.row, outlier_cell.col), 0.0f,
                  0.05f);

      for (const auto& pt : obstacles.points) {
        EXPECT_LT(pt.z, 0.65f);
      }
    }

    TEST(GroundSegmentationTest,
         PassesUnderLowTunnelCeilingOnFlatAndSlopedFloor) {
      GroundGridConfig config{};
      config.dimension = 10.0;
      config.resolution = 0.15;
      config.min_distance = 0.2;
      config.ceiling_clearance = 0.20;

      // Case 1: RMUL 2027 style flat tunnel (25 cm ceiling above 0.0 m floor,
      // 80 cm wide corridor with side walls at y = +-0.45 m).
      RollingGridMap flat_map(config.dimension, config.resolution);
      GroundSegmentation seg(config);
      const guga_common::Point3d lidar{0.0, 0.0, 0.18};

      auto flat_tunnel = makeFlatGround(-3.5, 3.5, 0.05, 0.0);
      // Tunnel roof at z in [0.25, 0.27] over x in [1.0, 1.8], y in [-0.4, 0.4]
      addBoxObstacle(flat_tunnel, 1.0, 1.8, -0.4, 0.4, 0.25, 0.27, 0.04);
      // Side walls at y = +-0.50 m from z = 0.05 to 0.50 m
      addBoxObstacle(flat_tunnel, 1.0, 1.8, 0.48, 0.52, 0.06, 0.50, 0.04);
      addBoxObstacle(flat_tunnel, 1.0, 1.8, -0.52, -0.48, 0.06, 0.50, 0.04);

      pcl::PointCloud<pcl::PointXYZI> obstacles;
      pcl::PointCloud<pcl::PointXYZI> ground;
      for (int iter = 0; iter < 4; ++iter) {
        seg.process(flat_tunnel, flat_tunnel, lidar, flat_map, obstacles,
                    ground);
      }

      size_t tunnel_interior_obstacles{};
      size_t side_wall_obstacles{};
      for (const auto& pt : obstacles.points) {
        if (pt.x >= 0.95f && pt.x <= 1.85f && std::abs(pt.y) <= 0.35f) {
          ++tunnel_interior_obstacles;
        }
        if (pt.x >= 0.95f && pt.x <= 1.85f && std::abs(pt.y) >= 0.45f) {
          ++side_wall_obstacles;
        }
      }
      EXPECT_EQ(tunnel_interior_obstacles, 0u);
      EXPECT_GT(side_wall_obstacles, 20u);

      // Verify tunnel floor cell variance stayed low (ceiling excluded from
      // insertCloud statistics).
      const GridCoord tunnel_cell = flat_map.worldToGrid(1.4, 0.0);
      ASSERT_TRUE(tunnel_cell.is_valid);
      EXPECT_LT(flat_map.variance()(tunnel_cell.row, tunnel_cell.col), 1.0e-3f);

      // Case 2: room_207 style 14-degree ramp entering a 26 cm low tunnel.
      RollingGridMap ramp_map(config.dimension, config.resolution);
      const double slope_rad = 14.0 * M_PI / 180.0;
      const double tan_slope = std::tan(slope_rad);
      auto ramp_tunnel = makeSlopedGround(-2.5, 2.5, 0.05, slope_rad);
      for (double x = 1.0; x <= 1.6; x += 0.04) {
        const double floor_z = x * tan_slope;
        for (double y = -0.35; y <= 0.35; y += 0.04) {
          pcl::PointXYZI roof{};
          roof.x = static_cast<float>(x);
          roof.y = static_cast<float>(y);
          roof.z = static_cast<float>(floor_z + 0.26);
          ramp_tunnel.push_back(roof);
        }
      }

      for (int iter = 0; iter < 5; ++iter) {
        seg.process(ramp_tunnel, ramp_tunnel, lidar, ramp_map, obstacles,
                    ground);
      }

      size_t ramp_tunnel_false_obstacles{};
      for (const auto& pt : obstacles.points) {
        if (pt.x >= 0.95f && pt.x <= 1.65f && std::abs(pt.y) <= 0.35f) {
          ++ramp_tunnel_false_obstacles;
        }
      }
      EXPECT_EQ(ramp_tunnel_false_obstacles, 0u);
    }

    TEST(GroundSegmentationTest,
         FloatingTunnelLintelWithFloorGapStaysAboveGroundAndOutOfObstacles) {
      GroundGridConfig config{};
      config.dimension = 10.0;
      config.resolution = 0.15;
      config.min_distance = 0.2;
      config.ceiling_clearance = 0.20;
      config.vis_max_obstacle_height = 2.5;

      RollingGridMap map(config.dimension, config.resolution);
      GroundSegmentation seg(config);
      const guga_common::Point3d lidar{0.0, 0.0, 0.18};

      // Build flat floor with a complete scan-ring gap directly underneath the
      // tunnel lintel (x in [1.0, 1.45], y in [-0.45, 0.45]), matching the
      // live RViz/Gazebo geometry where only the floating lintel is hit.
      pcl::PointCloud<pcl::PointXYZI> cloud;
      for (double x = -3.0; x <= 3.0; x += 0.05) {
        for (double y = -3.0; y <= 3.0; y += 0.05) {
          if (x >= 0.98 && x <= 1.47 && std::abs(y) <= 0.45) {
            continue;
          }
          pcl::PointXYZI pt{};
          pt.x = static_cast<float>(x);
          pt.y = static_cast<float>(y);
          pt.z = 0.0f;
          cloud.push_back(pt);
        }
      }
      // Dense flat tunnel lintel at z = 0.25..0.27 m over the floor gap.
      addBoxObstacle(cloud, 1.05, 1.40, -0.40, 0.40, 0.25, 0.27, 0.03);

      pcl::PointCloud<pcl::PointXYZI> obstacles;
      pcl::PointCloud<pcl::PointXYZI> ground;
      pcl::PointCloud<pcl::PointXYZI> vis_obstacles;
      for (int iter = 0; iter < 5; ++iter) {
        seg.processWithAnchor(cloud, cloud, lidar, 0.0f, map, obstacles, ground,
                              &vis_obstacles);
      }

      const GridCoord lintel_cell = map.worldToGrid(1.20, 0.0);
      ASSERT_TRUE(lintel_cell.is_valid);
      EXPECT_NEAR(map.ground()(lintel_cell.row, lintel_cell.col), 0.0f, 0.03f);

      size_t lintel_in_ground{};
      size_t lintel_in_obstacles{};
      size_t lintel_in_vis{};
      for (const auto& pt : ground.points) {
        if (pt.z > 0.20f) {
          ++lintel_in_ground;
        }
      }
      for (const auto& pt : obstacles.points) {
        if (pt.x >= 0.95f && pt.x <= 1.50f && std::abs(pt.y) <= 0.45f) {
          ++lintel_in_obstacles;
        }
      }
      for (const auto& pt : vis_obstacles.points) {
        if (pt.x >= 1.00f && pt.x <= 1.45f && std::abs(pt.y) <= 0.42f
            && pt.z >= 0.24f) {
          ++lintel_in_vis;
        }
      }

      EXPECT_EQ(lintel_in_ground, 0u);
      EXPECT_EQ(lintel_in_obstacles, 0u);
      EXPECT_GT(lintel_in_vis, 50u);
    }

    TEST(GroundSegmentationTest,
         RearTiltedBlindZoneLintelDoesNotCorruptGroundMap) {
      GroundGridConfig config{};
      config.dimension = 10.0;
      config.resolution = 0.15;
      config.min_distance = 0.15;
      config.ceiling_clearance = 0.20;
      config.vis_max_obstacle_height = 2.5;

      RollingGridMap map(config.dimension, config.resolution);
      GroundSegmentation seg(config);
      const guga_common::Point3d lidar{0.0, 0.0, 0.18};

      // Simulate a 10-deg forward-tilted Mid-360 whose rear half (+x > 0) has
      // a +3 deg upward minimum beam: zero floor hits for x > 0, only flat
      // floor behind (x <= 0), a tunnel lintel at x in [1.1, 1.4], z in
      // [0.25, 0.35], and side walls whose lowest visible hit rises gradually
      // from z = 0.05 to 0.35 along x.
      pcl::PointCloud<pcl::PointXYZI> cloud;
      for (double x = -3.0; x <= 0.0; x += 0.05) {
        for (double y = -3.0; y <= 3.0; y += 0.05) {
          pcl::PointXYZI pt{};
          pt.x = static_cast<float>(x);
          pt.y = static_cast<float>(y);
          pt.z = 0.0f;
          cloud.push_back(pt);
        }
      }
      // Rising grazing hits along left/right side walls (y = +-0.55 m)
      for (double x = 0.15; x <= 1.50; x += 0.05) {
        const double min_ray_z = 0.18 + x * std::tan(3.0 * M_PI / 180.0);
        for (double z = min_ray_z; z <= 0.60; z += 0.04) {
          for (double sy : {-0.55, 0.55}) {
            pcl::PointXYZI pt{};
            pt.x = static_cast<float>(x);
            pt.y = static_cast<float>(sy);
            pt.z = static_cast<float>(z);
            cloud.push_back(pt);
          }
        }
      }
      // Tunnel lintel seen across the rear blind zone (only z in [0.25, 0.35]).
      addBoxObstacle(cloud, 1.10, 1.40, -0.45, 0.45, 0.25, 0.35, 0.04);

      pcl::PointCloud<pcl::PointXYZI> obstacles;
      pcl::PointCloud<pcl::PointXYZI> ground;
      pcl::PointCloud<pcl::PointXYZI> vis_obstacles;
      for (int iter = 0; iter < 6; ++iter) {
        seg.processWithAnchor(cloud, cloud, lidar, 0.0f, map, obstacles, ground,
                              &vis_obstacles);
      }

      const GridCoord lintel_cell = map.worldToGrid(1.25, 0.0);
      ASSERT_TRUE(lintel_cell.is_valid);
      EXPECT_NEAR(map.ground()(lintel_cell.row, lintel_cell.col), 0.0f, 0.03f);

      size_t lintel_in_ground{};
      size_t lintel_in_obstacles{};
      for (const auto& pt : ground.points) {
        if (pt.x > 0.90f && pt.z > 0.20f) {
          ++lintel_in_ground;
        }
      }
      for (const auto& pt : obstacles.points) {
        if (pt.x >= 1.00f && pt.x <= 1.50f && std::abs(pt.y) <= 0.45f) {
          ++lintel_in_obstacles;
        }
      }
      EXPECT_EQ(lintel_in_ground, 0u);
      EXPECT_EQ(lintel_in_obstacles, 0u);
      EXPECT_GT(vis_obstacles.size(), 50u);
    }

    TEST(GroundSegmentationTest,
         SupportsMultipleIndependentInstancesAndFastRuntime) {
      GroundGridConfig small_cfg{};
      small_cfg.dimension = 6.0;
      small_cfg.resolution = 0.15;

      GroundGridConfig large_cfg{};
      large_cfg.dimension = 12.0;
      large_cfg.resolution = 0.15;

      RollingGridMap small_map(small_cfg.dimension, small_cfg.resolution);
      RollingGridMap large_map(large_cfg.dimension, large_cfg.resolution);
      GroundSegmentation small_seg(small_cfg);
      GroundSegmentation large_seg(large_cfg);

      const guga_common::Point3d lidar{0.0, 0.0, 0.227};
      auto cloud = makeFlatGround(-4.5, 4.5, 0.13, 0.0);  // ~4900 points
      pcl::PointCloud<pcl::PointXYZI> obstacles;
      pcl::PointCloud<pcl::PointXYZI> ground;

      small_seg.process(cloud, cloud, lidar, small_map, obstacles, ground);
      large_seg.process(cloud, cloud, lidar, large_map, obstacles, ground);
      EXPECT_NE(small_map.size(), large_map.size());

      const auto start = std::chrono::steady_clock::now();
      constexpr int BENCH_ITERS = 20;
      for (int iter = 0; iter < BENCH_ITERS; ++iter) {
        large_seg.process(cloud, cloud, lidar, large_map, obstacles, ground);
      }
      const auto end = std::chrono::steady_clock::now();
      const double avg_ms =
          std::chrono::duration<double, std::milli>(end - start).count()
          / static_cast<double>(BENCH_ITERS);
      std::cout << "[BENCH] GroundGrid 81x81 (" << cloud.size()
                << " pts): avg = " << avg_ms << " ms/frame\n";
      EXPECT_LT(avg_ms, 15.0);
    }

  }  // namespace
}  // namespace groundgrid
