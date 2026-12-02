#include "groundgrid/rolling_grid_map.hpp"

#include <gtest/gtest.h>

#include <cmath>

namespace groundgrid {
  namespace {

    TEST(RollingGridMapTest, ConfiguresOddSizeAndSymmetricCoordinates) {
      RollingGridMap map(12.0, 0.15);
      EXPECT_EQ(map.size(), 81);
      EXPECT_EQ(map.centerIndex(), 40);
      EXPECT_FALSE(map.isInitialized());

      map.move(1.5, -0.75, -0.2f);
      EXPECT_TRUE(map.isInitialized());

      const GridCoord center = map.worldToGrid(map.centerX(), map.centerY());
      EXPECT_TRUE(center.is_valid);
      EXPECT_EQ(center.row, map.centerIndex());
      EXPECT_EQ(center.col, map.centerIndex());

      double world_x{};
      double world_y{};
      map.gridToWorld(center.row, center.col, world_x, world_y);
      EXPECT_NEAR(world_x, map.centerX(), 1.0e-9);
      EXPECT_NEAR(world_y, map.centerY(), 1.0e-9);
    }

    TEST(RollingGridMapTest,
         MovePreservesOverlappingDataAndInitializesNewEdges) {
      RollingGridMap map(1.5, 0.25);
      ASSERT_EQ(map.size(), 7);

      map.move(0.0, 0.0, 0.0f);
      const GridCoord landmark_before = map.worldToGrid(0.5, 0.25);
      ASSERT_TRUE(landmark_before.is_valid);

      map.ground()(landmark_before.row, landmark_before.col) = 1.25f;
      map.groundPatch()(landmark_before.row, landmark_before.col) = 0.85f;

      map.move(0.5, 0.25, -0.5f);
      const GridCoord landmark_after = map.worldToGrid(0.5, 0.25);
      ASSERT_TRUE(landmark_after.is_valid);
      EXPECT_EQ(landmark_after.row, map.centerIndex());
      EXPECT_EQ(landmark_after.col, map.centerIndex());
      EXPECT_FLOAT_EQ(map.ground()(landmark_after.row, landmark_after.col),
                      1.25f);
      EXPECT_FLOAT_EQ(map.groundPatch()(landmark_after.row, landmark_after.col),
                      0.85f);

      const int last_idx = map.size() - 1;
      EXPECT_FLOAT_EQ(map.ground()(last_idx, last_idx), -0.5f);
      EXPECT_FLOAT_EQ(map.groundPatch()(last_idx, last_idx), 0.0f);
    }

    TEST(RollingGridMapTest, LargeJumpReinitializesCleanly) {
      RollingGridMap map(2.0, 0.25);
      map.move(0.0, 0.0, 0.0f);
      map.ground().setConstant(5.0f);

      map.move(50.0, -30.0, -1.2f);
      EXPECT_FLOAT_EQ(map.ground()(map.centerIndex(), map.centerIndex()),
                      -1.2f);
      EXPECT_FLOAT_EQ(map.groundPatch()(map.centerIndex(), map.centerIndex()),
                      RollingGridMap::INITIAL_GROUND_CONFIDENCE);
    }

    TEST(RollingGridMapTest, PerFrameResetSupportsNegativeHeights) {
      RollingGridMap map(2.0, 0.25);
      map.move(0.0, 0.0, -2.0f);
      map.resetPerFrameLayers();

      const int c = map.centerIndex();
      EXPECT_LT(map.maxGroundHeight()(c, c), -1.0e30f);
      EXPECT_GT(map.minGroundHeight()(c, c), 1.0e30f);
    }

  }  // namespace
}  // namespace groundgrid
