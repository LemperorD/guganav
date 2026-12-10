#include "guga_decision_common/semantic_map.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

namespace {

  constexpr double kPi = 3.14159265358979323846;
  constexpr double kFoldedThreshold = -80.0 * kPi / 180.0;

}  // namespace

TEST(SemanticMapGeometryTest, PointToSegmentDistance) {
  EXPECT_DOUBLE_EQ(guga_decision_common::geometry::pointToSegmentDistance(
                       1.0, 1.0, {0.0, 0.0}, {2.0, 0.0}),
                   1.0);
  EXPECT_DOUBLE_EQ(guga_decision_common::geometry::pointToSegmentDistance(
                       3.0, 4.0, {0.0, 0.0}, {0.0, 0.0}),
                   5.0);
}

TEST(SemanticMapGeometryTest, RegionDistanceUsesHalfWidth) {
  const guga_decision_common::SemanticRegion region{
      {0.0, 0.0},
      {2.0, 0.0},
      0.4, 0.0
  };

  EXPECT_DOUBLE_EQ(
      guga_decision_common::geometry::regionDistance(region, 1.0, 0.2), 0.0);
  EXPECT_NEAR(guga_decision_common::geometry::regionDistance(region, 1.0, 1.0),
              0.6, 1e-12);
}

TEST(SemanticMapControlTest, LocksChassisWhileNearAndNotFolded) {
  EXPECT_EQ(guga_decision_common::geometry::chassisControllable(
                true, true, 0.0, kFoldedThreshold),
            std::uint8_t{1});
}

TEST(SemanticMapControlTest, ReturnsControlAfterFoldCompletes) {
  EXPECT_EQ(guga_decision_common::geometry::chassisControllable(
                true, true, -90.0 * kPi / 180.0, kFoldedThreshold),
            std::uint8_t{2});
}

TEST(SemanticMapControlTest, NeverLocksWithoutValidInputs) {
  EXPECT_EQ(guga_decision_common::geometry::chassisControllable(
                false, true, 0.0, kFoldedThreshold),
            std::uint8_t{2});
  EXPECT_EQ(guga_decision_common::geometry::chassisControllable(
                true, false, 0.0, kFoldedThreshold),
            std::uint8_t{2});
}
