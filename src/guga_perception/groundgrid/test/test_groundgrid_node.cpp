#include "groundgrid/groundgrid_node.hpp"

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <gtest/gtest.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <thread>

namespace groundgrid {
  namespace {

    pcl::PointCloud<pcl::PointXYZI> makeSceneCloud(bool with_dynamic_obstacle) {
      pcl::PointCloud<pcl::PointXYZI> cloud;
      for (double x = -3.0; x <= 3.0; x += 0.08) {
        for (double y = -3.0; y <= 3.0; y += 0.08) {
          pcl::PointXYZI pt{};
          pt.x = static_cast<float>(x);
          pt.y = static_cast<float>(y);
          pt.z = 0.0f;
          cloud.push_back(pt);
        }
      }
      if (with_dynamic_obstacle) {
        for (double x = 1.4; x <= 1.7; x += 0.05) {
          for (double y = -0.2; y <= 0.2; y += 0.05) {
            for (double z = 0.12; z <= 0.35; z += 0.05) {
              pcl::PointXYZI pt{};
              pt.x = static_cast<float>(x);
              pt.y = static_cast<float>(y);
              pt.z = static_cast<float>(z);
              cloud.push_back(pt);
            }
          }
        }
      }
      return cloud;
    }

    class GroundGridNodeTest : public ::testing::Test {
    protected:
      static void SetUpTestSuite() {
        if (!rclcpp::ok()) {
          rclcpp::init(0, nullptr);
        }
      }

      static void TearDownTestSuite() {
        if (rclcpp::ok()) {
          rclcpp::shutdown();
        }
      }
    };

    TEST_F(GroundGridNodeTest, SlidingWindowClearsDynamicObstaclePromptly) {
      rclcpp::NodeOptions options;
      options.parameter_overrides({
          rclcpp::Parameter("dimension", 10.0),
          rclcpp::Parameter("resolution", 0.15),
          rclcpp::Parameter("accumulate_frames", 3),
          rclcpp::Parameter("obstacle_frames", 1),
          rclcpp::Parameter("min_distance", 0.3),
      });

      auto node = std::make_shared<GroundGridNode>(options);
      const guga_common::Point3d lidar{0.0, 0.0, 0.227};

      const auto with_obs = makeSceneCloud(true);
      const auto clear_scene = makeSceneCloud(false);

      ASSERT_TRUE(node->processFrame(clear_scene, lidar, 1.0));
      ASSERT_TRUE(node->processFrame(clear_scene, lidar, 1.02));
      ASSERT_TRUE(node->processFrame(with_obs, lidar, 1.04));

      EXPECT_GT(node->obstacleCloud().size(), 10u);
      EXPECT_FALSE(node->frameReturnCloud().empty());
      for (const auto& pt : node->frameReturnCloud().points) {
        EXPECT_FLOAT_EQ(pt.intensity, 0.0f);
      }

      // Next single clean frame should clear dynamic obstacle immediately when
      // obstacle_frames == 1.
      ASSERT_TRUE(node->processFrame(clear_scene, lidar, 1.06));
      EXPECT_EQ(node->obstacleCloud().size(), 0u);
    }

    TEST_F(GroundGridNodeTest, PublishesTopicsOverRos2WithExpectedMetadata) {
      rclcpp::NodeOptions options;
      options.parameter_overrides({
          rclcpp::Parameter("dimension", 10.0),
          rclcpp::Parameter("resolution", 0.15),
          rclcpp::Parameter("accumulate_frames", 2),
          rclcpp::Parameter("obstacle_frames", 1),
      });

      auto gg_node = std::make_shared<GroundGridNode>(options);
      auto tester = std::make_shared<rclcpp::Node>("groundgrid_tester");

      auto odom_pub = tester->create_publisher<nav_msgs::msg::Odometry>(
          "lidar_odometry", 5);
      auto scan_pub = tester->create_publisher<sensor_msgs::msg::PointCloud2>(
          "registered_scan", 5);

      sensor_msgs::msg::PointCloud2::SharedPtr received_terrain;
      sensor_msgs::msg::PointCloud2::SharedPtr received_returns;
      sensor_msgs::msg::PointCloud2::SharedPtr received_ground;
      sensor_msgs::msg::PointCloud2::SharedPtr received_segmented;
      nav_msgs::msg::OccupancyGrid::SharedPtr received_grid;
      visualization_msgs::msg::Marker::SharedPtr received_mesh;

      auto terrain_sub =
          tester->create_subscription<sensor_msgs::msg::PointCloud2>(
              "terrain_map", 5,
              [&](sensor_msgs::msg::PointCloud2::SharedPtr msg) {
                received_terrain = msg;
              });
      auto returns_sub =
          tester->create_subscription<sensor_msgs::msg::PointCloud2>(
              "terrain_returns_current", 5,
              [&](sensor_msgs::msg::PointCloud2::SharedPtr msg) {
                received_returns = msg;
              });
      auto ground_sub =
          tester->create_subscription<sensor_msgs::msg::PointCloud2>(
              "groundgrid/ground_cloud", 5,
              [&](sensor_msgs::msg::PointCloud2::SharedPtr msg) {
                received_ground = msg;
              });
      auto segmented_sub =
          tester->create_subscription<sensor_msgs::msg::PointCloud2>(
              "groundgrid/segmented_cloud", 5,
              [&](sensor_msgs::msg::PointCloud2::SharedPtr msg) {
                received_segmented = msg;
              });
      auto grid_sub = tester->create_subscription<nav_msgs::msg::OccupancyGrid>(
          "groundgrid/elevation_grid", 5,
          [&](nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
            received_grid = msg;
          });
      auto mesh_sub =
          tester->create_subscription<visualization_msgs::msg::Marker>(
              "groundgrid/elevation_mesh", 5,
              [&](visualization_msgs::msg::Marker::SharedPtr msg) {
                received_mesh = msg;
              });

      rclcpp::executors::SingleThreadedExecutor exec;
      exec.add_node(gg_node);
      exec.add_node(tester);

      nav_msgs::msg::Odometry odom_msg;
      odom_msg.header.frame_id = "odom";
      odom_msg.pose.pose.position.x = 0.0;
      odom_msg.pose.pose.position.y = 0.0;
      odom_msg.pose.pose.position.z = 0.227;

      const auto scene = makeSceneCloud(true);
      sensor_msgs::msg::PointCloud2 scan_msg;
      pcl::toROSMsg(scene, scan_msg);
      scan_msg.header.frame_id = "odom";
      scan_msg.header.stamp = rclcpp::Time(123456000000LL);

      const auto deadline = std::chrono::steady_clock::now()
                            + std::chrono::seconds(2);
      while (std::chrono::steady_clock::now() < deadline
             && (!received_terrain || !received_returns || !received_ground
                 || !received_segmented || !received_grid || !received_mesh)) {
        odom_pub->publish(odom_msg);
        scan_pub->publish(scan_msg);
        exec.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
      }

      ASSERT_NE(received_terrain, nullptr);
      ASSERT_NE(received_returns, nullptr);
      ASSERT_NE(received_ground, nullptr);
      ASSERT_NE(received_segmented, nullptr);
      ASSERT_NE(received_grid, nullptr);
      ASSERT_NE(received_mesh, nullptr);

      EXPECT_EQ(received_terrain->header.frame_id, "odom");
      EXPECT_EQ(received_returns->header.frame_id, "odom");
      EXPECT_EQ(received_ground->header.frame_id, "odom");
      EXPECT_EQ(received_segmented->header.frame_id, "odom");
      EXPECT_EQ(received_grid->header.frame_id, "odom");
      EXPECT_EQ(received_mesh->header.frame_id, "odom");
      EXPECT_EQ(rclcpp::Time(received_terrain->header.stamp).nanoseconds(),
                123456000000LL);
      EXPECT_GT(received_grid->info.width, 0u);
      EXPECT_EQ(received_mesh->type,
                visualization_msgs::msg::Marker::TRIANGLE_LIST);
      EXPECT_GT(received_mesh->points.size(), 0u);
      EXPECT_EQ(received_mesh->points.size() % 3u, 0u);
      EXPECT_EQ(received_mesh->points.size(), received_mesh->colors.size());
      EXPECT_LE(received_returns->width * received_returns->height, 720u);
    }

    TEST_F(GroundGridNodeTest, TransformsSensorFrameCloudViaTfAndAnchorsBaseZ) {
      rclcpp::NodeOptions options;
      // Mirror navigation_launch.py ComposableNode intra-process setting so
      // /tf_static TRANSIENT_LOCAL compatibility is regression-tested.
      options.use_intra_process_comms(true);
      options.parameter_overrides({
          rclcpp::Parameter("scan_topic", std::string("livox/lidar")),
          rclcpp::Parameter("odom_frame", std::string("odom")),
          rclcpp::Parameter("base_frame", std::string("base_footprint")),
          rclcpp::Parameter("dimension", 10.0),
          rclcpp::Parameter("resolution", 0.15),
          rclcpp::Parameter("accumulate_frames", 1),
          rclcpp::Parameter("obstacle_frames", 1),
          rclcpp::Parameter("point_stride", 1),
      });

      auto gg_node = std::make_shared<GroundGridNode>(options);
      auto tester = std::make_shared<rclcpp::Node>("groundgrid_tf_tester");
      tf2_ros::StaticTransformBroadcaster static_tf(tester);

      // Publish odom -> base_footprint (z = 0.0) and odom -> front_mid360 (z =
      // 0.23).
      geometry_msgs::msg::TransformStamped tf_base;
      tf_base.header.frame_id = "odom";
      tf_base.child_frame_id = "base_footprint";
      tf_base.transform.translation.x = 1.0;
      tf_base.transform.translation.y = -2.0;
      tf_base.transform.translation.z = 0.0;
      tf_base.transform.rotation.w = 1.0;

      geometry_msgs::msg::TransformStamped tf_lidar;
      tf_lidar.header.frame_id = "odom";
      tf_lidar.child_frame_id = "front_mid360";
      tf_lidar.transform.translation.x = 1.0;
      tf_lidar.transform.translation.y = -2.0;
      tf_lidar.transform.translation.z = 0.23;
      tf_lidar.transform.rotation.w = 1.0;
      static_tf.sendTransform(
          std::vector<geometry_msgs::msg::TransformStamped>{tf_base, tf_lidar});

      auto scan_pub = tester->create_publisher<sensor_msgs::msg::PointCloud2>(
          "livox/lidar", 5);
      sensor_msgs::msg::PointCloud2::SharedPtr received_seg;
      visualization_msgs::msg::Marker::SharedPtr received_mesh;
      auto seg_sub = tester->create_subscription<sensor_msgs::msg::PointCloud2>(
          "groundgrid/segmented_cloud", 5,
          [&](sensor_msgs::msg::PointCloud2::SharedPtr msg) {
            received_seg = msg;
          });
      auto mesh_sub =
          tester->create_subscription<visualization_msgs::msg::Marker>(
              "groundgrid/elevation_mesh", 5,
              [&](visualization_msgs::msg::Marker::SharedPtr msg) {
                received_mesh = msg;
              });

      // Build sensor-frame cloud: flat ground at z_sensor = -0.23 (odom z =
      // 0.0)
      // + tall wall at x_sensor = 2.0, z_sensor in [-0.1, 1.5].
      pcl::PointCloud<pcl::PointXYZI> sensor_cloud;
      for (double x = -3.0; x <= 3.0; x += 0.08) {
        for (double y = -3.0; y <= 3.0; y += 0.08) {
          pcl::PointXYZI pt{};
          pt.x = static_cast<float>(x);
          pt.y = static_cast<float>(y);
          pt.z = -0.23f;
          sensor_cloud.push_back(pt);
        }
      }
      for (double y = -1.0; y <= 1.0; y += 0.06) {
        for (double z = -0.10; z <= 1.20; z += 0.06) {
          pcl::PointXYZI pt{};
          pt.x = 2.0f;
          pt.y = static_cast<float>(y);
          pt.z = static_cast<float>(z);
          sensor_cloud.push_back(pt);
        }
      }

      sensor_msgs::msg::PointCloud2 scan_msg;
      pcl::toROSMsg(sensor_cloud, scan_msg);
      scan_msg.header.frame_id = "front_mid360";
      scan_msg.header.stamp = gg_node->get_clock()->now();

      rclcpp::executors::SingleThreadedExecutor exec;
      exec.add_node(gg_node);
      exec.add_node(tester);

      const auto deadline = std::chrono::steady_clock::now()
                            + std::chrono::seconds(2);
      while (std::chrono::steady_clock::now() < deadline
             && (!received_seg || !received_mesh)) {
        scan_msg.header.stamp = gg_node->get_clock()->now();
        scan_pub->publish(scan_msg);
        exec.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
      }

      ASSERT_NE(received_seg, nullptr);
      ASSERT_NE(received_mesh, nullptr);
      EXPECT_GT(received_seg->width * received_seg->height, 2000u);
      EXPECT_GT(received_mesh->points.size(), 1000u);
      const int center = gg_node->gridMap().centerIndex();
      EXPECT_NEAR(gg_node->gridMap().ground()(center, center), 0.0f, 0.02f);
    }

    TEST_F(GroundGridNodeTest,
           KeepsStaticWallFixedWhileRobotSpinsWithDelayedTf) {
      rclcpp::NodeOptions options;
      options.use_intra_process_comms(true);
      options.parameter_overrides({
          rclcpp::Parameter("scan_topic", std::string("livox/lidar")),
          rclcpp::Parameter("odom_frame", std::string("odom")),
          rclcpp::Parameter("base_frame", std::string("base_footprint")),
          rclcpp::Parameter("dimension", 10.0),
          rclcpp::Parameter("resolution", 0.15),
          rclcpp::Parameter("accumulate_frames", 1),
          rclcpp::Parameter("obstacle_frames", 1),
          rclcpp::Parameter("point_stride", 1),
          rclcpp::Parameter("tf_wait_timeout_sec", 2.0),
      });

      auto gg_node = std::make_shared<GroundGridNode>(options);
      auto tester = std::make_shared<rclcpp::Node>("groundgrid_spin_tester");
      tf2_ros::TransformBroadcaster dyn_tf(tester);

      auto make_yaw_tf = [](const std::string& child, double z, double yaw_rad,
                            int64_t stamp_ns) {
        geometry_msgs::msg::TransformStamped tf_msg;
        tf_msg.header.frame_id = "odom";
        tf_msg.child_frame_id = child;
        tf_msg.header.stamp = rclcpp::Time(stamp_ns);
        tf_msg.transform.translation.z = z;
        tf_msg.transform.rotation.z = std::sin(0.5 * yaw_rad);
        tf_msg.transform.rotation.w = std::cos(0.5 * yaw_rad);
        return tf_msg;
      };

      auto scan_pub = tester->create_publisher<sensor_msgs::msg::PointCloud2>(
          "livox/lidar", 5);
      sensor_msgs::msg::PointCloud2::SharedPtr received_terrain;
      auto terrain_sub =
          tester->create_subscription<sensor_msgs::msg::PointCloud2>(
              "terrain_map", 5,
              [&](sensor_msgs::msg::PointCloud2::SharedPtr msg) {
                received_terrain = msg;
              });

      rclcpp::executors::SingleThreadedExecutor exec;
      exec.add_node(gg_node);
      exec.add_node(tester);

      // Publish initial TF at t = 1.00 s with yaw = 0 rad.
      constexpr double OMEGA_RAD_S = 2.0;
      constexpr int64_t T0_NS = 1000000000LL;
      constexpr int64_t T_SCAN_NS = 1200000000LL;
      constexpr int64_t T1_NS = 1250000000LL;

      for (int i = 0; i < 4; ++i) {
        dyn_tf.sendTransform(std::vector<geometry_msgs::msg::TransformStamped>{
            make_yaw_tf("base_footprint", 0.0, 0.0, T0_NS),
            make_yaw_tf("front_mid360", 0.23, 0.0, T0_NS)});
        exec.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }

      // Build a world-fixed scene at t = 1.20 s (true yaw = +0.40 rad = 22.9
      // deg): flat ground z=0 and static wall strictly along odom x = 2.5 m.
      const double true_yaw = OMEGA_RAD_S * 0.20;
      const double c = std::cos(-true_yaw);
      const double s = std::sin(-true_yaw);
      pcl::PointCloud<pcl::PointXYZI> sensor_cloud;
      for (double wx = -3.0; wx <= 3.0; wx += 0.08) {
        for (double wy = -3.0; wy <= 3.0; wy += 0.08) {
          pcl::PointXYZI pt{};
          pt.x = static_cast<float>(c * wx - s * wy);
          pt.y = static_cast<float>(s * wx + c * wy);
          pt.z = -0.23f;
          sensor_cloud.push_back(pt);
        }
      }
      for (double wy = -1.0; wy <= 1.0; wy += 0.06) {
        for (double wz = 0.18; wz <= 0.50; wz += 0.06) {
          constexpr double WALL_X = 2.5;
          pcl::PointXYZI pt{};
          pt.x = static_cast<float>(c * WALL_X - s * wy);
          pt.y = static_cast<float>(s * WALL_X + c * wy);
          pt.z = static_cast<float>(wz - 0.23);
          sensor_cloud.push_back(pt);
        }
      }

      sensor_msgs::msg::PointCloud2 scan_msg;
      pcl::toROSMsg(sensor_cloud, scan_msg);
      scan_msg.header.frame_id = "front_mid360";
      scan_msg.header.stamp = rclcpp::Time(T_SCAN_NS);
      scan_pub->publish(scan_msg);

      // Spin before TF catches up to T_SCAN_NS: must NOT emit a twisted wall
      // using stale T0_NS pose.
      for (int i = 0; i < 6; ++i) {
        exec.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
      }
      EXPECT_EQ(received_terrain, nullptr);

      // Now publish TF at t = 1.25 s (yaw = +0.50 rad) so TF2 can SLERP-
      // interpolate the exact sensor pose at t = 1.20 s.
      const double yaw_t1 = OMEGA_RAD_S * 0.25;
      const auto deadline = std::chrono::steady_clock::now()
                            + std::chrono::seconds(2);
      while (std::chrono::steady_clock::now() < deadline && !received_terrain) {
        dyn_tf.sendTransform(std::vector<geometry_msgs::msg::TransformStamped>{
            make_yaw_tf("base_footprint", 0.0, yaw_t1, T1_NS),
            make_yaw_tf("front_mid360", 0.23, yaw_t1, T1_NS)});
        exec.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
      }

      ASSERT_NE(received_terrain, nullptr);
      EXPECT_EQ(rclcpp::Time(received_terrain->header.stamp).nanoseconds(),
                T_SCAN_NS);

      pcl::PointCloud<pcl::PointXYZI> terrain_out;
      pcl::fromROSMsg(*received_terrain, terrain_out);
      ASSERT_GT(terrain_out.size(), 50u);
      for (const auto& pt : terrain_out.points) {
        EXPECT_NEAR(pt.x, 2.5f, 0.05f);
      }
    }

    TEST_F(GroundGridNodeTest,
           FiltersPointsInsideGimbalSelfFilterBoxAndAllowsDynamicCenterShift) {
      rclcpp::NodeOptions options;
      options.use_intra_process_comms(true);
      options.parameter_overrides({
          rclcpp::Parameter("scan_topic", std::string("livox/lidar")),
          rclcpp::Parameter("odom_frame", std::string("odom")),
          rclcpp::Parameter("base_frame", std::string("base_footprint")),
          rclcpp::Parameter("self_filter_frame",
                            std::string("gimbal_yaw_odom")),
          rclcpp::Parameter("self_filter_box_enable", true),
          rclcpp::Parameter("self_filter_box_center",
                            std::vector<double>{0.0, 0.0, 0.10}),
          rclcpp::Parameter("self_filter_box_size",
                            std::vector<double>{0.40, 0.40, 0.36}),
          rclcpp::Parameter("self_filter_radius", 0.05),
          rclcpp::Parameter("min_distance", 0.10),
          rclcpp::Parameter("dimension", 10.0),
          rclcpp::Parameter("resolution", 0.15),
          rclcpp::Parameter("accumulate_frames", 1),
          rclcpp::Parameter("obstacle_frames", 1),
          rclcpp::Parameter("point_stride", 1),
      });

      auto gg_node = std::make_shared<GroundGridNode>(options);
      auto tester = std::make_shared<rclcpp::Node>("groundgrid_box_tester");
      tf2_ros::StaticTransformBroadcaster static_tf(tester);

      // Reality-like offset mounting: gimbal_yaw_odom is at z=0.133 above
      // base_footprint; front_mid360 is offset (+0.20, 0.0, +0.10) from
      // gimbal_yaw_odom.
      geometry_msgs::msg::TransformStamped tf_base;
      tf_base.header.frame_id = "odom";
      tf_base.child_frame_id = "base_footprint";
      tf_base.transform.rotation.w = 1.0;

      geometry_msgs::msg::TransformStamped tf_gimbal;
      tf_gimbal.header.frame_id = "base_footprint";
      tf_gimbal.child_frame_id = "gimbal_yaw_odom";
      tf_gimbal.transform.translation.z = 0.133;
      tf_gimbal.transform.rotation.w = 1.0;

      geometry_msgs::msg::TransformStamped tf_lidar;
      tf_lidar.header.frame_id = "gimbal_yaw_odom";
      tf_lidar.child_frame_id = "front_mid360";
      tf_lidar.transform.translation.x = 0.20;
      tf_lidar.transform.translation.z = 0.10;
      tf_lidar.transform.rotation.w = 1.0;

      static_tf.sendTransform(std::vector<geometry_msgs::msg::TransformStamped>{
          tf_base, tf_gimbal, tf_lidar});

      auto scan_pub = tester->create_publisher<sensor_msgs::msg::PointCloud2>(
          "livox/lidar", 5);
      sensor_msgs::msg::PointCloud2::SharedPtr received_terrain;
      visualization_msgs::msg::MarkerArray::SharedPtr received_box;
      auto terrain_sub =
          tester->create_subscription<sensor_msgs::msg::PointCloud2>(
              "terrain_map", 5,
              [&](sensor_msgs::msg::PointCloud2::SharedPtr msg) {
                received_terrain = msg;
              });
      auto box_sub =
          tester->create_subscription<visualization_msgs::msg::MarkerArray>(
              "groundgrid/self_filter_box", 5,
              [&](visualization_msgs::msg::MarkerArray::SharedPtr msg) {
                received_box = msg;
              });

      // Scene in front_mid360 frame (origin at odom x=0.20, z=0.233):
      // - Flat ground at odom z = 0.0 (z_sensor = -0.233)
      // - Gimbal mast point inside box at gimbal (0.0, 0.0, 0.10) -> sensor
      //   (-0.20, 0.0, 0.0) -> odom (0.0, 0.0, 0.233)
      // - Close obstacle on unobstructed front side at gimbal (+0.35, 0.0,
      // 0.10)
      //   -> sensor (+0.15, 0.0, 0.0) -> odom (0.35, 0.0, 0.233), ONLY 15 cm
      //   from LiDAR (would be deleted by old 0.38/0.50 m sphere, must
      //   survive!)
      pcl::PointCloud<pcl::PointXYZI> sensor_cloud;
      for (double gx = -3.0; gx <= 3.0; gx += 0.08) {
        for (double gy = -3.0; gy <= 3.0; gy += 0.08) {
          pcl::PointXYZI pt{};
          pt.x = static_cast<float>(gx - 0.20);
          pt.y = static_cast<float>(gy);
          pt.z = -0.233f;
          sensor_cloud.push_back(pt);
        }
      }
      for (double dy = -0.05; dy <= 0.05; dy += 0.025) {
        pcl::PointXYZI mast{};
        mast.x = -0.20f;
        mast.y = static_cast<float>(dy);
        mast.z = 0.0f;
        sensor_cloud.push_back(mast);

        pcl::PointXYZI near_obs{};
        near_obs.x = 0.15f;
        near_obs.y = static_cast<float>(dy);
        near_obs.z = 0.0f;
        sensor_cloud.push_back(near_obs);
      }

      sensor_msgs::msg::PointCloud2 scan_msg;
      pcl::toROSMsg(sensor_cloud, scan_msg);
      scan_msg.header.frame_id = "front_mid360";

      rclcpp::executors::SingleThreadedExecutor exec;
      exec.add_node(gg_node);
      exec.add_node(tester);

      const auto deadline = std::chrono::steady_clock::now()
                            + std::chrono::seconds(2);
      while (std::chrono::steady_clock::now() < deadline
             && (!received_terrain || !received_box)) {
        scan_msg.header.stamp = gg_node->get_clock()->now();
        scan_pub->publish(scan_msg);
        exec.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
      }

      ASSERT_NE(received_terrain, nullptr);
      ASSERT_NE(received_box, nullptr);
      ASSERT_EQ(received_box->markers.size(), 3u);
      EXPECT_EQ(received_box->markers[0].header.frame_id, "gimbal_yaw_odom");

      pcl::PointCloud<pcl::PointXYZI> terrain_out;
      pcl::fromROSMsg(*received_terrain, terrain_out);
      bool saw_mast = false;
      bool saw_near_front_obs = false;
      for (const auto& pt : terrain_out.points) {
        if (std::abs(pt.x - 0.0f) < 0.05f && std::abs(pt.y) < 0.10f) {
          saw_mast = true;
        }
        if (std::abs(pt.x - 0.35f) < 0.05f && std::abs(pt.y) < 0.10f) {
          saw_near_front_obs = true;
        }
      }
      EXPECT_FALSE(saw_mast);
      EXPECT_TRUE(saw_near_front_obs);

      // Dynamically shift box center to +0.35 m so it now covers near_obs and
      // exposes mast!
      const auto set_res = gg_node->set_parameter(rclcpp::Parameter(
          "self_filter_box_center", std::vector<double>{0.35, 0.0, 0.10}));
      ASSERT_TRUE(set_res.successful);

      // Drain any messages published before the parameter update and require a
      // fresh scan stamped strictly after the update.
      exec.spin_some();
      const rclcpp::Time t_after_update = gg_node->get_clock()->now()
                                          + rclcpp::Duration::from_seconds(0.1);
      received_terrain.reset();
      received_box.reset();
      const auto deadline2 = std::chrono::steady_clock::now()
                             + std::chrono::seconds(2);
      while (std::chrono::steady_clock::now() < deadline2) {
        scan_msg.header.stamp = t_after_update;
        scan_pub->publish(scan_msg);
        exec.spin_some();
        if (received_terrain && received_box
            && rclcpp::Time(received_terrain->header.stamp) >= t_after_update
            && !received_box->markers.empty()
            && std::abs(received_box->markers[0].pose.position.x - 0.35)
                   < 1.0e-3) {
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
      }

      ASSERT_NE(received_terrain, nullptr);
      ASSERT_NE(received_box, nullptr);
      EXPECT_NEAR(received_box->markers[0].pose.position.x, 0.35, 1.0e-6);

      pcl::fromROSMsg(*received_terrain, terrain_out);
      saw_mast = false;
      saw_near_front_obs = false;
      for (const auto& pt : terrain_out.points) {
        if (std::abs(pt.x - 0.0f) < 0.05f && std::abs(pt.y) < 0.10f) {
          saw_mast = true;
        }
        if (std::abs(pt.x - 0.35f) < 0.05f && std::abs(pt.y) < 0.10f) {
          saw_near_front_obs = true;
        }
      }
      EXPECT_TRUE(saw_mast);
      EXPECT_FALSE(saw_near_front_obs);
    }

    TEST_F(GroundGridNodeTest,
           SupportsIntraProcessWithTransientLocalStaticMapAndGicpGating) {
      rclcpp::NodeOptions options;
      options.use_intra_process_comms(true);
      options.parameter_overrides({
          rclcpp::Parameter("dimension", 10.0),
          rclcpp::Parameter("resolution", 0.15),
          rclcpp::Parameter("accumulate_frames", 1),
          rclcpp::Parameter("obstacle_frames", 1),
          rclcpp::Parameter("min_distance", 0.2),
          rclcpp::Parameter("obstacle_filter_log_odds_enable", true),
          rclcpp::Parameter("obstacle_filter_static_wall_mask_enable", true),
          rclcpp::Parameter("obstacle_filter_dimension", 10.0),
          rclcpp::Parameter("obstacle_filter_resolution", 0.05),
          rclcpp::Parameter("obstacle_filter_static_wall_band_m", 0.06),
          rclcpp::Parameter("obstacle_filter_require_gicp_fine", true),
      });

      // Constructing with use_intra_process_comms(true) must NOT throw on
      // TRANSIENT_LOCAL /map subscription.
      auto gg_node = std::make_shared<GroundGridNode>(options);
      auto tester = std::make_shared<rclcpp::Node>("card_ab_tester");

      auto static_tf_broadcaster =
          std::make_shared<tf2_ros::StaticTransformBroadcaster>(tester);
      geometry_msgs::msg::TransformStamped map_to_odom;
      map_to_odom.header.stamp = tester->get_clock()->now();
      map_to_odom.header.frame_id = "map";
      map_to_odom.child_frame_id = "odom";
      map_to_odom.transform.rotation.w = 1.0;
      static_tf_broadcaster->sendTransform(map_to_odom);

      auto map_pub = tester->create_publisher<nav_msgs::msg::OccupancyGrid>(
          "map", rclcpp::QoS(1).reliable().transient_local());
      auto gicp_pub = tester->create_publisher<std_msgs::msg::UInt8>(
          "gicp_state", 5);

      nav_msgs::msg::OccupancyGrid static_map;
      static_map.header.frame_id = "map";
      static_map.info.resolution = 0.05f;
      static_map.info.width = 120;
      static_map.info.height = 120;
      static_map.info.origin.position.x = -3.0;
      static_map.info.origin.position.y = -3.0;
      static_map.info.origin.orientation.w = 1.0;
      static_map.data.assign(120 * 120, 0);
      // Static wall at x = 2.00 m -> col = (2.0 - (-3.0)) / 0.05 = 100
      for (uint32_t row = 0; row < 120; ++row) {
        static_map.data[row * 120 + 100] = 100;
      }
      map_pub->publish(static_map);

      nav_msgs::msg::OccupancyGrid::SharedPtr received_obs_grid;
      sensor_msgs::msg::PointCloud2::SharedPtr received_masked;
      auto obs_grid_sub =
          tester->create_subscription<nav_msgs::msg::OccupancyGrid>(
              "groundgrid/obstacle_grid", 5,
              [&](nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
                received_obs_grid = msg;
              });
      auto masked_sub =
          tester->create_subscription<sensor_msgs::msg::PointCloud2>(
              "groundgrid/masked_wall_cloud", 5,
              [&](sensor_msgs::msg::PointCloud2::SharedPtr msg) {
                received_masked = msg;
              });

      rclcpp::executors::SingleThreadedExecutor exec;
      exec.add_node(gg_node);
      exec.add_node(tester);

      std_msgs::msg::UInt8 gicp_fine;
      gicp_fine.data = 1;  // FINE

      const auto wait_deadline = std::chrono::steady_clock::now()
                                 + std::chrono::seconds(2);
      while (std::chrono::steady_clock::now() < wait_deadline
             && !gg_node->obstacleFilter().hasStaticMap()) {
        gicp_pub->publish(gicp_fine);
        exec.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
      }
      ASSERT_TRUE(gg_node->obstacleFilter().hasStaticMap());

      // Build scene with flat ground + static wall at x=2.0 m + corridor
      // dynamic obstacle at x=1.2 m, y=0.0 m.
      auto scene = makeSceneCloud(false);
      for (double y = -0.3; y <= 0.3; y += 0.04) {
        for (double z = 0.15; z <= 0.40; z += 0.05) {
          pcl::PointXYZI wall_pt{};
          wall_pt.x = 2.00f;
          wall_pt.y = static_cast<float>(y);
          wall_pt.z = static_cast<float>(z);
          scene.push_back(wall_pt);
        }
      }
      for (double y = -0.15; y <= 0.15; y += 0.04) {
        for (double z = 0.15; z <= 0.35; z += 0.05) {
          pcl::PointXYZI dyn_pt{};
          dyn_pt.x = 1.20f;
          dyn_pt.y = static_cast<float>(y);
          dyn_pt.z = static_cast<float>(z);
          scene.push_back(dyn_pt);
        }
      }

      const guga_common::Point3d lidar{0.0, 0.0, 0.227};

      // Feed 2 frames while gicp_state == FINE.
      for (int frame = 0; frame < 2; ++frame) {
        gicp_pub->publish(gicp_fine);
        exec.spin_some();
        ASSERT_TRUE(gg_node->processFrame(scene, lidar, 1.0 + 0.05 * frame));
        exec.spin_some();
      }

      EXPECT_TRUE(gg_node->isStaticWallMaskActive());
      EXPECT_GT(gg_node->maskedWallCloud().size(), 5u);

      bool saw_corridor_obs = false;
      bool saw_static_wall = false;
      for (const auto& pt : gg_node->obstacleCloud().points) {
        if (std::abs(pt.x - 1.20f) < 0.08f && std::abs(pt.y) < 0.20f) {
          saw_corridor_obs = true;
        }
        if (std::abs(pt.x - 2.00f) < 0.08f && std::abs(pt.y) < 0.35f) {
          saw_static_wall = true;
        }
      }
      EXPECT_TRUE(saw_corridor_obs);
      EXPECT_FALSE(saw_static_wall);

      // Pump executor to receive obstacle_grid & masked_wall_cloud topics.
      const auto pub_deadline = std::chrono::steady_clock::now()
                                + std::chrono::seconds(1);
      while (std::chrono::steady_clock::now() < pub_deadline
             && (!received_obs_grid || !received_masked)) {
        exec.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      ASSERT_NE(received_obs_grid, nullptr);
      ASSERT_NE(received_masked, nullptr);
      EXPECT_EQ(received_obs_grid->header.frame_id, "odom");
      EXPECT_NEAR(received_obs_grid->info.resolution, 0.05f, 1.0e-5f);

      // Drop gicp_state to LOST (3): static wall mask must deactivate and
      // restore wall points after 2 frames as fallback.
      std_msgs::msg::UInt8 gicp_lost;
      gicp_lost.data = 3;
      for (int frame = 0; frame < 3; ++frame) {
        gicp_pub->publish(gicp_lost);
        exec.spin_some();
        ASSERT_TRUE(gg_node->processFrame(scene, lidar, 2.0 + 0.05 * frame));
        exec.spin_some();
      }
      EXPECT_FALSE(gg_node->isStaticWallMaskActive());

      saw_static_wall = false;
      for (const auto& pt : gg_node->obstacleCloud().points) {
        if (std::abs(pt.x - 2.00f) < 0.08f && std::abs(pt.y) < 0.35f) {
          saw_static_wall = true;
        }
      }
      EXPECT_TRUE(saw_static_wall);
    }

  }  // namespace
}  // namespace groundgrid
