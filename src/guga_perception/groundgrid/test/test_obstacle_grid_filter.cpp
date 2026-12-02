#include "groundgrid/obstacle_grid_filter.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

namespace groundgrid {
  namespace {

    pcl::PointXYZI makePoint(double x, double y, double z = 0.25) {
      pcl::PointXYZI pt{};
      pt.x = static_cast<float>(x);
      pt.y = static_cast<float>(y);
      pt.z = static_cast<float>(z);
      return pt;
    }

    Transform2D identityTransform() {
      Transform2D tf{};
      tf.cos_yaw = 1.0;
      tf.sin_yaw = 0.0;
      tf.is_valid = true;
      return tf;
    }

    bool hasPointNear(const pcl::PointCloud<pcl::PointXYZI>& cloud, double x,
                      double y, double tol = 0.04) {
      for (const auto& pt : cloud.points) {
        if (std::hypot(static_cast<double>(pt.x) - x,
                       static_cast<double>(pt.y) - y)
            <= tol) {
          return true;
        }
      }
      return false;
    }

    TEST(ObstacleGridFilterTest,
         RejectsSingleFrameNoiseAndConfirmsAfterTwoFrames) {
      ObstacleFilterConfig cfg{};
      cfg.log_odds_enable = true;
      cfg.dimension = 8.0;
      cfg.resolution = 0.05;
      cfg.log_odds_hit = 1.2f;
      cfg.log_odds_occ_threshold = 2.0f;

      ObstacleGridFilter filter(cfg);
      const guga_common::Point3d origin{0.0, 0.0, 0.2};
      const pcl::PointCloud<pcl::PointXYZI> empty_rays;
      pcl::PointCloud<pcl::PointXYZI> filtered;

      // 10 points hitting the same 5 cm cell in a single frame must be
      // frame-normalized to a single +log_odds_hit (1.2 < 2.0).
      pcl::PointCloud<pcl::PointXYZI> single_frame_burst;
      for (int i = 0; i < 10; ++i) {
        single_frame_burst.push_back(makePoint(1.50, 0.0, 0.20 + 0.02 * i));
      }

      filter.update(single_frame_burst, empty_rays, origin, Transform2D{},
                    false, filtered);
      EXPECT_TRUE(filtered.empty());

      // Second frame confirms the obstacle (2.4 >= 2.0).
      pcl::PointCloud<pcl::PointXYZI> second_frame;
      second_frame.push_back(makePoint(1.50, 0.0, 0.35));
      filter.update(second_frame, empty_rays, origin, Transform2D{}, false,
                    filtered);
      ASSERT_EQ(filtered.size(), 1u);
      EXPECT_TRUE(hasPointNear(filtered, 1.50, 0.0, 0.03));
      EXPECT_NEAR(filtered[0].z, 0.35f, 1.0e-4f);
    }

    TEST(ObstacleGridFilterTest,
         HysteresisPreventsOneFrameFlickerAndClearsDynamicObstacle) {
      ObstacleFilterConfig cfg{};
      cfg.log_odds_enable = true;
      cfg.dimension = 8.0;
      cfg.resolution = 0.05;
      cfg.log_odds_hit = 1.2f;
      cfg.log_odds_miss = 0.85f;
      cfg.log_odds_occ_threshold = 2.0f;
      cfg.log_odds_free_threshold = -0.8f;

      ObstacleGridFilter filter(cfg);
      const guga_common::Point3d origin{0.0, 0.0, 0.2};
      const pcl::PointCloud<pcl::PointXYZI> empty_cloud;
      pcl::PointCloud<pcl::PointXYZI> obs_cloud;
      obs_cloud.push_back(makePoint(1.50, 0.0, 0.30));
      pcl::PointCloud<pcl::PointXYZI> clearing_ray;
      clearing_ray.push_back(makePoint(3.00, 0.0, 0.10));

      pcl::PointCloud<pcl::PointXYZI> filtered;
      filter.update(obs_cloud, empty_cloud, origin, Transform2D{}, false,
                    filtered);
      filter.update(obs_cloud, empty_cloud, origin, Transform2D{}, false,
                    filtered);
      ASSERT_TRUE(hasPointNear(filtered, 1.50, 0.0));

      // Single miss ray drops log-odds from 2.4 -> 1.55 (> -0.8): stays
      // occupied.
      filter.update(empty_cloud, clearing_ray, origin, Transform2D{}, false,
                    filtered);
      EXPECT_TRUE(hasPointNear(filtered, 1.50, 0.0));

      // Subsequent clearing rays push log-odds <= -0.8 and clear the cell.
      for (int i = 0; i < 3; ++i) {
        filter.update(empty_cloud, clearing_ray, origin, Transform2D{}, false,
                      filtered);
      }
      EXPECT_FALSE(hasPointNear(filtered, 1.50, 0.0));
    }

    TEST(ObstacleGridFilterTest,
         RaytraceEndpointMarginPreservesRealWallWhileClearingCorridor) {
      ObstacleFilterConfig cfg{};
      cfg.log_odds_enable = true;
      cfg.dimension = 8.0;
      cfg.resolution = 0.05;
      cfg.raytrace_endpoint_margin = 0.12;

      ObstacleGridFilter filter(cfg);
      const guga_common::Point3d origin{0.0, 0.0, 0.2};
      const pcl::PointCloud<pcl::PointXYZI> empty_cloud;

      pcl::PointCloud<pcl::PointXYZI> initial_obs;
      initial_obs.push_back(makePoint(1.00, 0.0, 0.30));  // dynamic in corridor
      initial_obs.push_back(makePoint(2.00, 0.0, 0.40));  // real wall

      pcl::PointCloud<pcl::PointXYZI> filtered;
      filter.update(initial_obs, empty_cloud, origin, Transform2D{}, false,
                    filtered);
      filter.update(initial_obs, empty_cloud, origin, Transform2D{}, false,
                    filtered);
      ASSERT_TRUE(hasPointNear(filtered, 1.00, 0.0));
      ASSERT_TRUE(hasPointNear(filtered, 2.00, 0.0));

      // Dynamic obstacle leaves; rays hit the wall at 2.00 m and brake 12 cm
      // before it (1.88 m), clearing 1.00 m while preserving the 2.00 m wall.
      pcl::PointCloud<pcl::PointXYZI> wall_return;
      wall_return.push_back(makePoint(2.00, 0.0, 0.40));
      for (int i = 0; i < 6; ++i) {
        filter.update(empty_cloud, wall_return, origin, Transform2D{}, false,
                      filtered);
      }
      EXPECT_FALSE(hasPointNear(filtered, 1.00, 0.0));
      EXPECT_TRUE(hasPointNear(filtered, 2.00, 0.0));
    }

    TEST(ObstacleGridFilterTest,
         StaticWallMaskBlocksMarkingInBandWithoutDeletingClearingRays) {
      ObstacleFilterConfig cfg{};
      cfg.log_odds_enable = true;
      cfg.static_wall_mask_enable = true;
      cfg.dimension = 8.0;
      cfg.resolution = 0.05;
      cfg.static_wall_band_m = 0.06;
      cfg.static_map_occupied_threshold = 65;

      ObstacleGridFilter filter(cfg);

      // Build 100x100 static map @ 0.05 m covering [-2.5, 2.5) with a wall at
      // x = 2.00 m (col = 90).
      constexpr uint32_t W = 100;
      constexpr uint32_t H = 100;
      std::vector<int8_t> map_data(W * H, 0);
      for (uint32_t row = 0; row < H; ++row) {
        map_data[row * W + 90] = 100;
      }
      filter.setStaticMap(W, H, 0.05, -2.5, -2.5, 0.0, map_data);
      ASSERT_TRUE(filter.hasStaticMap());

      const guga_common::Point3d origin{0.0, 0.0, 0.2};
      const Transform2D map_from_odom = identityTransform();
      const pcl::PointCloud<pcl::PointXYZI> empty_cloud;
      pcl::PointCloud<pcl::PointXYZI> filtered;
      pcl::PointCloud<pcl::PointXYZI> masked;

      // Confirm dynamic obstacle in corridor at x = 1.20 m.
      pcl::PointCloud<pcl::PointXYZI> corridor_obs;
      corridor_obs.push_back(makePoint(1.20, 0.0, 0.30));
      filter.update(corridor_obs, empty_cloud, origin, map_from_odom, true,
                    filtered, &masked);
      filter.update(corridor_obs, empty_cloud, origin, map_from_odom, true,
                    filtered, &masked);
      ASSERT_TRUE(hasPointNear(filtered, 1.20, 0.0));

      // Now dynamic obstacle leaves. LiDAR hits the static wall (and 5 cm
      // jitter in front of it at 1.97 m) and also produces a corridor obstacle
      // at 1.50 m (outside the ±6 cm band).
      pcl::PointCloud<pcl::PointXYZI> scan_obs;
      scan_obs.push_back(makePoint(2.02, 0.0, 0.35));   // exact wall cell
      scan_obs.push_back(makePoint(1.97, 0.0, 0.35));   // within ±6 cm band
      scan_obs.push_back(makePoint(1.50, 0.40, 0.30));  // new corridor obstacle

      pcl::PointCloud<pcl::PointXYZI> wall_return;
      wall_return.push_back(makePoint(2.02, 0.0, 0.35));

      for (int i = 0; i < 6; ++i) {
        filter.update(scan_obs, wall_return, origin, map_from_odom, true,
                      filtered, &masked);
      }

      // Wall and its ±6 cm jitter are masked; old corridor ghost at 1.20 m is
      // cleared by the preserved ray; new corridor obstacle at (1.50, 0.40)
      // survives.
      EXPECT_EQ(masked.size(), 2u);
      EXPECT_FALSE(hasPointNear(filtered, 2.02, 0.0, 0.08));
      EXPECT_FALSE(hasPointNear(filtered, 1.97, 0.0, 0.08));
      EXPECT_FALSE(hasPointNear(filtered, 1.20, 0.0));
      EXPECT_TRUE(hasPointNear(filtered, 1.50, 0.40));
    }

    TEST(ObstacleGridFilterTest,
         PurgesLegacyWallCellsOnFineTransitionAndRestoresOnLost) {
      ObstacleFilterConfig cfg{};
      cfg.log_odds_enable = true;
      cfg.static_wall_mask_enable = true;
      cfg.dimension = 8.0;
      cfg.resolution = 0.05;
      cfg.static_wall_band_m = 0.06;

      ObstacleGridFilter filter(cfg);
      constexpr uint32_t W = 100;
      constexpr uint32_t H = 100;
      std::vector<int8_t> map_data(W * H, 0);
      for (uint32_t row = 0; row < H; ++row) {
        map_data[row * W + 90] = 100;  // x in [2.00, 2.05)
      }
      filter.setStaticMap(W, H, 0.05, -2.5, -2.5, 0.0, map_data);

      const guga_common::Point3d origin{0.0, 0.0, 0.2};
      const Transform2D map_from_odom = identityTransform();
      const pcl::PointCloud<pcl::PointXYZI> empty_cloud;
      pcl::PointCloud<pcl::PointXYZI> wall_obs;
      wall_obs.push_back(makePoint(2.02, 0.0, 0.35));
      pcl::PointCloud<pcl::PointXYZI> filtered;

      // Phase 1: INITIAL (static_wall_active = false) -> wall is marked online.
      filter.update(wall_obs, empty_cloud, origin, map_from_odom, false,
                    filtered);
      filter.update(wall_obs, empty_cloud, origin, map_from_odom, false,
                    filtered);
      ASSERT_TRUE(hasPointNear(filtered, 2.02, 0.0));

      // Phase 2: FINE (static_wall_active = true) -> legacy wall purged
      // immediately.
      filter.update(wall_obs, empty_cloud, origin, map_from_odom, true,
                    filtered);
      EXPECT_FALSE(hasPointNear(filtered, 2.02, 0.0, 0.08));

      // Phase 3: LOST (static_wall_active = false) -> wall restored in 2
      // frames as safety fallback.
      filter.update(wall_obs, empty_cloud, origin, map_from_odom, false,
                    filtered);
      filter.update(wall_obs, empty_cloud, origin, map_from_odom, false,
                    filtered);
      EXPECT_TRUE(hasPointNear(filtered, 2.02, 0.0));
    }

    TEST(ObstacleGridFilterTest,
         RollingWindowPreservesConfirmedObstaclesAcrossRobotMotion) {
      ObstacleFilterConfig cfg{};
      cfg.log_odds_enable = true;
      cfg.dimension = 8.0;
      cfg.resolution = 0.05;

      ObstacleGridFilter filter(cfg);
      const pcl::PointCloud<pcl::PointXYZI> empty_cloud;
      pcl::PointCloud<pcl::PointXYZI> obs;
      obs.push_back(makePoint(2.00, 0.50, 0.30));
      pcl::PointCloud<pcl::PointXYZI> filtered;

      const guga_common::Point3d start_origin{0.0, 0.0, 0.2};
      filter.update(obs, empty_cloud, start_origin, Transform2D{}, false,
                    filtered);
      filter.update(obs, empty_cloud, start_origin, Transform2D{}, false,
                    filtered);
      ASSERT_TRUE(hasPointNear(filtered, 2.00, 0.50));

      // Robot translates in odom without seeing the obstacle again; rolling
      // shift must preserve its world position.
      const guga_common::Point3d moved_origin{0.35, -0.25, 0.2};
      filter.update(empty_cloud, empty_cloud, moved_origin, Transform2D{},
                    false, filtered);
      EXPECT_TRUE(hasPointNear(filtered, 2.00, 0.50));
    }

    TEST(ObstacleGridFilterTest,
         SupportsNonIdentityMapFromOdomAndRotatedStaticMap) {
      ObstacleFilterConfig cfg{};
      cfg.log_odds_enable = false;
      cfg.static_wall_mask_enable = true;
      cfg.static_wall_band_m = 0.05;

      ObstacleGridFilter filter(cfg);
      constexpr uint32_t W = 40;
      constexpr uint32_t H = 40;
      std::vector<int8_t> map_data(W * H, 0);
      // Local cell (col=20, row=10) -> local (1.025, 0.525)
      map_data[10 * W + 20] = 100;
      // Static map origin at (1.0, 2.0), yaw = +pi/2:
      // map_x = 1.0 - local_y = 0.475, map_y = 2.0 + local_x = 3.025
      filter.setStaticMap(W, H, 0.05, 1.0, 2.0, M_PI_2, map_data);

      // map_from_odom: rotate +pi/2 and translate (+0.475, +1.025):
      // odom (2.0, 0.0) -> map (0.475, 3.025)
      Transform2D map_from_odom{};
      map_from_odom.tx = 0.475;
      map_from_odom.ty = 1.025;
      map_from_odom.cos_yaw = 0.0;
      map_from_odom.sin_yaw = 1.0;
      map_from_odom.is_valid = true;

      EXPECT_TRUE(filter.isInsideStaticWallMask(2.0, 0.0, map_from_odom));
      EXPECT_FALSE(filter.isInsideStaticWallMask(0.0, 0.0, map_from_odom));
    }

  }  // namespace
}  // namespace groundgrid
