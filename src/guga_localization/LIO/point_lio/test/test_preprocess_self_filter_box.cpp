#include <gtest/gtest.h>

#include <cmath>
#include <memory>

#include "point_lio/utilities/preprocess.h"

namespace {

  TEST(PreprocessSelfFilterBoxTest,
       FiltersGimbalBoxAndKeepsUnobstructedNearPoints) {
    PreprocessParams params{};
    params.lidar_type = AVIA;
    params.point_filter_num = 1;
    params.scan_lines = 4;
    params.blind = 0.05;
    params.det_range = 40.0;
    params.self_filter_box.enabled = true;
    params.self_filter_box.frame = "gimbal_yaw_odom";
    params.self_filter_box.center = Eigen::Vector3f(0.0F, 0.0F, 0.10F);
    params.self_filter_box.size = Eigen::Vector3f(0.40F, 0.40F, 0.36F);

    Preprocess preprocess;
    preprocess.configure(params);

    // Reality-like mounting: front_mid360 offset (+0.0912, -0.0912, +0.094)
    // with roll=-15 deg, yaw=-135 deg in gimbal_yaw_odom.
    const float roll = -static_cast<float>(M_PI) / 12.0F;
    const float yaw = -3.0F * static_cast<float>(M_PI) / 4.0F;
    const Eigen::Matrix3f rot =
        (Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ())
         * Eigen::AngleAxisf(roll, Eigen::Vector3f::UnitX()))
            .toRotationMatrix();
    const Eigen::Vector3f trans(0.0912F, -0.0912F, 0.094F);
    preprocess.setSelfFilterBoxTransform(rot, trans);

    // Inverse transform to synthesize sensor points from known gimbal points.
    auto gimbalToLidar = [&](const Eigen::Vector3f& p_gimbal) {
      return rot.transpose() * (p_gimbal - trans);
    };

    const Eigen::Vector3f p_mast_lidar = gimbalToLidar(
        Eigen::Vector3f(0.0F, 0.0F, 0.10F));
    const Eigen::Vector3f p_near_outside_lidar = gimbalToLidar(
        Eigen::Vector3f(0.25F, -0.25F, 0.10F));
    const Eigen::Vector3f p_floor_under_box_lidar = gimbalToLidar(
        Eigen::Vector3f(0.0F, 0.0F, -0.133F));

    EXPECT_TRUE(preprocess.isInsideSelfFilterBox(
        p_mast_lidar.x(), p_mast_lidar.y(), p_mast_lidar.z()));
    // Unobstructed near obstacle only ~22 cm from LiDAR must survive!
    EXPECT_LT(p_near_outside_lidar.norm(), 0.30F);
    EXPECT_FALSE(preprocess.isInsideSelfFilterBox(p_near_outside_lidar.x(),
                                                  p_near_outside_lidar.y(),
                                                  p_near_outside_lidar.z()));
    // Floor at z=-0.133 m (below box min z=-0.08 m) must survive!
    EXPECT_FALSE(preprocess.isInsideSelfFilterBox(p_floor_under_box_lidar.x(),
                                                  p_floor_under_box_lidar.y(),
                                                  p_floor_under_box_lidar.z()));

    // Verify end-to-end Livox CustomMsg handler drops mast and keeps
    // unobstructed near obstacle & floor.
    auto msg = std::make_shared<livox_ros_driver2::msg::CustomMsg>();
    auto addPoint = [&](const Eigen::Vector3f& p, uint32_t offset_ns) {
      livox_ros_driver2::msg::CustomPoint cp{};
      cp.x = p.x();
      cp.y = p.y();
      cp.z = p.z();
      cp.reflectivity = 100;
      cp.tag = 0x10;
      cp.line = 0;
      cp.offset_time = offset_ns;
      msg->points.push_back(cp);
    };
    // aviaHandler starts at index 1.
    addPoint(Eigen::Vector3f(10.0F, 0.0F, 0.0F), 0);
    addPoint(p_mast_lidar, 1000);
    addPoint(p_near_outside_lidar, 2000);
    addPoint(p_floor_under_box_lidar, 3000);
    msg->point_num = static_cast<uint32_t>(msg->points.size());

    auto out = std::make_shared<PointCloudXYZI>();
    preprocess.process(msg, out);
    EXPECT_EQ(out->size(), 2u);
  }

}  // namespace
