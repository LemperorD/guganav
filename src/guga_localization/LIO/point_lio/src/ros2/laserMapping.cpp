/**
 * @file laserMapping.cpp
 * @brief Point-LIO 主处理流程 (laserMapping 节点)
 *
 * 这是 Point-LIO 的核心主循环, 负责:
 * - **节点初始化**: ROS2 订阅/发布/参数解析
 * - **主循环** (500Hz): 同步→预测→更新→建图→发布
 *
 * 主循环流水线:
 * @code
 *   sync_packages()            // 1. LiDAR-IMU 时间同步
 *   ↓
 *   p_imu->Process()           // 2. IMU 预处理 (初始化/重力对齐; 去畸变预留)
 *   ↓
 *   downSizeFilterSurf         // 3. 体素降采样
 *   ↓
 *   EKF Predict + Update       // 4. 迭代卡尔曼 (逐点)
 *   ↓
 *   MapIncremental             // 5. 增量地图更新 (iVox)
 *   ↓
 *   publish_odometry/path等    // 6. 发布里程计/路径/点云/TF
 * @endcode
 *
 * 两种 EKF 模式:
 * IMU 驱动预测, 激光做量测更新
 *   角速度和加速度本身被估计, 每帧同时做激光量测和 IMU 量测更新
 */

#include <chrono>
#include <filesystem>
#include <iomanip>
#include <sstream>
#include <string>
#include <thread>

#include "point_lio/ros2/laserMapping.h"
#include "point_lio/core/FrameProcessor.h"
#include "point_lio/ros2/ros_time.h"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<LaserMappingNode>();
  node->runCalibration();
  node->startProcessing();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.spin();
  rclcpp::shutdown();
  return 0;
}

LaserMappingNode::LaserMappingNode()
    : rclcpp::Node("laserMapping"), processor_(stage_, data_handler_, state_) {
  callback_group_ = create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive);
  initializeParameters();
  frame_publisher_.configure(this, config_.publish);
  processor_.initialize();

  RCLCPP_INFO(get_logger(), "lidar_type: %d.", config_.lidar.lidar_type);

  initializeRos2Interfaces();
}

void LaserMappingNode::runCalibration() {
  RCLCPP_INFO(get_logger(), "标定开始: IMU 重力对齐与初始地图");

  while (rclcpp::ok() && stage_ != PointLioStage::TRACKING) {
    rclcpp::spin_some(shared_from_this());
    resolveSelfFilterBoxTf();
    if (!processor_.calibrate()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
  if (data_handler_.init_map_cloud != nullptr) {
    sensor_msgs::msg::PointCloud2 map_msg;
    pcl::toROSMsg(*data_handler_.init_map_cloud, map_msg);
    map_msg.header.stamp = get_ros_time(processor_.lidarEndTime());
    map_msg.header.frame_id = "camera_init";
    frame_publisher_.publishMap(map_msg);
  }
  RCLCPP_INFO(get_logger(), "标定完成, 初始地图已发布, 进入跟踪");
}

void LaserMappingNode::startProcessing() {
  processing_timer_ = create_wall_timer(
      std::chrono::milliseconds(2), [this]() { processIteration(); },
      callback_group_);
}

void LaserMappingNode::initializeParameters() {
  try {
    config_.imu.check_saturation = this->declare_parameter<bool>("check_satu",
                                                                 true);
    config_.mapping.init_map_size = static_cast<int>(
        this->declare_parameter<long>("init_map_size", 100));

    config_.imu.saturation_acc = this->declare_parameter<double>(
        "mapping.satu_acc", 3.0);
    config_.imu.saturation_gyro = this->declare_parameter<double>(
        "mapping.satu_gyro", 35.0);
    config_.imu.acc_norm = this->declare_parameter<double>("mapping.acc_norm",
                                                           1.0);

    // 六面标定 (scripts/imu_calib) 结果, 关闭时这些参数不读也不生效.
    config_.imu.calib_enable = this->declare_parameter<bool>(
        "mapping.imu_calib_enable", false);
    const auto acc_bias = this->declare_parameter<std::vector<double>>(
        "mapping.imu_acc_bias", std::vector<double>{0.0, 0.0, 0.0});
    const auto gyro_bias = this->declare_parameter<std::vector<double>>(
        "mapping.imu_gyro_bias", std::vector<double>{0.0, 0.0, 0.0});
    const auto acc_correction = this->declare_parameter<std::vector<double>>(
        "mapping.imu_acc_correction",
        std::vector<double>{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0});

    if (acc_bias.size() == 3) {
      config_.imu.acc_bias = Eigen::Vector3d(acc_bias[0], acc_bias[1],
                                             acc_bias[2]);
    } else if (config_.imu.calib_enable) {
      RCLCPP_WARN(get_logger(), "imu_acc_bias 需要 3 个数, 当前 %zu 个",
                  acc_bias.size());
    }
    if (gyro_bias.size() == 3) {
      config_.imu.gyro_bias = Eigen::Vector3d(gyro_bias[0], gyro_bias[1],
                                              gyro_bias[2]);
    } else if (config_.imu.calib_enable) {
      RCLCPP_WARN(get_logger(), "imu_gyro_bias 需要 3 个数, 当前 %zu 个",
                  gyro_bias.size());
    }
    if (acc_correction.size() == 9) {
      Eigen::Matrix3d matrix = Eigen::Matrix3d::Identity();
      for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) {
          matrix(row, column) = acc_correction[row * 3 + column];
        }
      }
      config_.imu.acc_correction = matrix;
    } else if (config_.imu.calib_enable) {
      RCLCPP_WARN(get_logger(), "imu_acc_correction 需要 9 个数, 当前 %zu 个",
                  acc_correction.size());
    }
    if (config_.imu.calib_enable) {
      RCLCPP_INFO(get_logger(),
                  "IMU 六面标定修正已启用 (bias [%.4f %.4f %.4f] m/s^2)",
                  config_.imu.acc_bias[0], config_.imu.acc_bias[1],
                  config_.imu.acc_bias[2]);
    }

    config_.lidar.plane_threshold = static_cast<float>(
        this->declare_parameter<double>("mapping.plane_thr", 0.05F));
    config_.lidar.preprocess.point_filter_num = static_cast<int>(
        this->declare_parameter<long>("point_filter_num", 2));

    config_.sensor.lidar_topic = this->declare_parameter<std::string>(
        "common.lid_topic", ".livox.lidar");
    config_.sensor.imu_topic = this->declare_parameter<std::string>(
        "common.imu_topic", ".livox.imu");

    config_.sensor.lidar_to_imu_time = this->declare_parameter<double>(
        "common.time_diff_lidar_to_imu", 0.0);

    config_.mapping.filter_size_surf = this->declare_parameter<double>(
        "filter_size_surf", 0.5);
    config_.mapping.filter_size_map = this->declare_parameter<double>(
        "filter_size_map", 0.5);
    config_.mapping.det_range = static_cast<float>(
        this->declare_parameter<double>("mapping.det_range", 300.F));
    config_.lidar.preprocess.det_range = config_.mapping.det_range;

    config_.lidar.point_covariance = this->declare_parameter<double>(
        "mapping.lidar_meas_cov", 0.1);
    config_.filter.acc_cov_input = this->declare_parameter<double>(
        "mapping.acc_cov_input", 0.1);
    config_.filter.gyr_cov_input = this->declare_parameter<double>(
        "mapping.gyr_cov_input", 0.1);
    config_.filter.gyr_cov_output = this->declare_parameter<double>(
        "mapping.gyr_cov_output", 0.1);
    config_.filter.acc_cov_output = this->declare_parameter<double>(
        "mapping.acc_cov_output", 0.1);
    config_.filter.b_gyr_cov = this->declare_parameter<double>(
        "mapping.b_gyr_cov", 0.0001);
    config_.filter.b_acc_cov = this->declare_parameter<double>(
        "mapping.b_acc_cov", 0.0001);
    config_.filter.init_omg_cov = this->declare_parameter<double>(
        "mapping.init_omg_cov", 0.01);
    config_.filter.init_acc_cov = this->declare_parameter<double>(
        "mapping.init_acc_cov", 0.01);
    config_.filter.init_b_gyr_cov = this->declare_parameter<double>(
        "mapping.init_b_gyr_cov", 0.001);
    config_.filter.init_b_acc_cov = this->declare_parameter<double>(
        "mapping.init_b_acc_cov", 0.001);
    config_.filter.init_gravity_cov = this->declare_parameter<double>(
        "mapping.init_gravity_cov", 1e-4);
    config_.imu.measurement_acc_cov = this->declare_parameter<double>(
        "mapping.imu_meas_acc_cov", 0.1);
    config_.imu.measurement_gyro_cov = this->declare_parameter<double>(
        "mapping.imu_meas_omg_cov", 0.1);
    config_.imu.acc_spike_thresh = this->declare_parameter<double>(
        "mapping.imu_acc_spike_thresh", 0.0);
    config_.imu.acc_spike_max = this->declare_parameter<double>(
        "mapping.imu_acc_spike_max", 0.0);
    config_.imu.acc_spike_confirm_count = static_cast<int>(
        this->declare_parameter<int64_t>("mapping.imu_acc_spike_confirm_count",
                                         2));

    config_.lidar.preprocess.blind = this->declare_parameter<double>(
        "preprocess.blind", 1.0);
    config_.lidar.preprocess.self_filter_box.enabled =
        this->declare_parameter<bool>("preprocess.self_filter_box.enable",
                                      false);
    config_.lidar.preprocess.self_filter_box.frame =
        this->declare_parameter<std::string>("preprocess.self_filter_box.frame",
                                             "gimbal_yaw_odom");
    const auto self_box_center = this->declare_parameter<std::vector<double>>(
        "preprocess.self_filter_box.center",
        std::vector<double>{0.0, 0.0, 0.10});
    const auto self_box_size = this->declare_parameter<std::vector<double>>(
        "preprocess.self_filter_box.size",
        std::vector<double>{0.56, 0.56, 0.42});
    if (self_box_center.size() == 3) {
      config_.lidar.preprocess.self_filter_box.center = Eigen::Vector3f(
          static_cast<float>(self_box_center[0]),
          static_cast<float>(self_box_center[1]),
          static_cast<float>(self_box_center[2]));
    } else if (config_.lidar.preprocess.self_filter_box.enabled) {
      RCLCPP_WARN(get_logger(),
                  "preprocess.self_filter_box.center 需要 3 个数, 沿用默认");
    }
    if (self_box_size.size() == 3 && self_box_size[0] > 0.0
        && self_box_size[1] > 0.0 && self_box_size[2] > 0.0) {
      config_.lidar.preprocess.self_filter_box.size = Eigen::Vector3f(
          static_cast<float>(self_box_size[0]),
          static_cast<float>(self_box_size[1]),
          static_cast<float>(self_box_size[2]));
    } else if (config_.lidar.preprocess.self_filter_box.enabled) {
      RCLCPP_WARN(get_logger(),
                  "preprocess.self_filter_box.size 需要 3 个正数, 沿用默认");
    }
    config_.lidar.lidar_type = static_cast<int>(
        this->declare_parameter<long>("preprocess.lidar_type", 1));
    config_.lidar.preprocess.lidar_type = config_.lidar.lidar_type;
    config_.lidar.preprocess.scan_lines = static_cast<int>(
        this->declare_parameter<long>("preprocess.scan_line", 16));
    config_.lidar.preprocess.scan_rate = static_cast<int>(
        this->declare_parameter<long>("preprocess.scan_rate", 10));
    config_.lidar.preprocess.timestamp_unit = static_cast<int>(
        this->declare_parameter<long>("preprocess.timestamp_unit", 1));
    config_.lidar.match_threshold = this->declare_parameter<double>(
        "mapping.match_s", 81);

    const auto gravity = this->declare_parameter<std::vector<double>>(
        "mapping.gravity", std::vector<double>());
    const auto gravity_init = this->declare_parameter<std::vector<double>>(
        "mapping.gravity_init", std::vector<double>());
    if (gravity.size() >= 3) {
      config_.imu.processor.gravity = V3D(gravity[0], gravity[1], gravity[2]);
    }
    if (gravity_init.size() >= 3) {
      config_.imu.processor.gravity_init = V3D(gravity_init[0], gravity_init[1],
                                               gravity_init[2]);
    }

    config_.sensor.extrinsic_t = this->declare_parameter<std::vector<double>>(
        "mapping.extrinsic_T", std::vector<double>());
    config_.sensor.extrinsic_r = this->declare_parameter<std::vector<double>>(
        "mapping.extrinsic_R", std::vector<double>());

    config_.mapping.publish_odometry_without_downsample =
        this->declare_parameter<bool>(
            "odometry.publish_odometry_without_downsample", false);
    config_.publish.scan_enabled = this->declare_parameter<bool>(
        "publish.scan_publish_en", true);
    config_.publish.debug_state_enabled = this->declare_parameter<bool>(
        "publish.debug_state_en", false);

    config_.publish.pcd_save_enabled = this->declare_parameter<bool>(
        "pcd_save.pcd_save_en", false);
    config_.publish.pcd_save_interval = static_cast<int>(
        this->declare_parameter<long>("pcd_save.interval", -1));
    config_.publish.pcd_save_path = this->declare_parameter<std::string>(
        "pcd_save.path", "");
    config_.publish.pcd_save_require_lost = this->declare_parameter<bool>(
        "pcd_save.require_lost", false);
    config_.publish.pcd_save_trigger_topic =
        this->declare_parameter<std::string>("pcd_save.trigger_topic", "");
    config_.publish.pcd_save_state_topic = this->declare_parameter<std::string>(
        "pcd_save.state_topic", "");
    config_.publish.pcd_save_reload_service =
        this->declare_parameter<std::string>("pcd_save.reload_service", "");
    config_.publish.pcd_save_suspect_build_delay_sec =
        this->declare_parameter<double>("pcd_save.suspect_build_delay_sec",
                                        3.0);
    config_.lidar.lidar_time_interval = this->declare_parameter<double>(
        "mapping.lidar_time_inte", 0.1);

    // 项目约定输出: 把点云与位姿换算到与底盘对齐的 odom 系后另行发布。
    // 这是原先 loam_interface 的职责。安装变换留空时在启动阶段从 TF 查询
    // base_frame <- lidar_frame, 与 loam_interface 的行为一致。
    config_.output_frame.odom_frame = this->declare_parameter<std::string>(
        "output_frame.odom_frame", "odom");
    config_.output_frame.lidar_frame = this->declare_parameter<std::string>(
        "output_frame.lidar_frame", "front_mid360");
    config_.output_frame.base_frame = this->declare_parameter<std::string>(
        "output_frame.base_frame", "base_footprint");
    config_.output_frame.registered_scan_topic =
        this->declare_parameter<std::string>(
            "output_frame.registered_scan_topic", "registered_scan");
    config_.output_frame.lidar_odometry_topic =
        this->declare_parameter<std::string>(
            "output_frame.lidar_odometry_topic", "lidar_odometry");
    config_.output_frame.z_filter.enabled = this->declare_parameter<bool>(
        "output_frame.z_filter.enable", false);
    config_.output_frame.z_filter.min_z = this->declare_parameter<double>(
        "output_frame.z_filter.min_z", -0.2);
    config_.output_frame.z_filter.max_z = this->declare_parameter<double>(
        "output_frame.z_filter.max_z", 1.0);
    if (config_.output_frame.z_filter.min_z
        > config_.output_frame.z_filter.max_z) {
      RCLCPP_ERROR(get_logger(),
                   "output_frame.z_filter 无效: min_z(%.3f) > max_z(%.3f), "
                   "已禁用 Z 滤波",
                   config_.output_frame.z_filter.min_z,
                   config_.output_frame.z_filter.max_z);
      config_.output_frame.z_filter.enabled = false;
    }
    config_.output_frame.body_to_base_t =
        this->declare_parameter<std::vector<double>>(
            "output_frame.body_to_base_t", std::vector<double>());
    config_.output_frame.body_to_base_r =
        this->declare_parameter<std::vector<double>>(
            "output_frame.body_to_base_r", std::vector<double>());
    config_.mapping.ivox_options.resolution_ = static_cast<float>(
        this->declare_parameter<double>("mapping.ivox_grid_resolution", 0.2));
    const int ivox_nearby_type = static_cast<int>(
        this->declare_parameter<long>("ivox_nearby_type", 18));
    if (ivox_nearby_type == 0) {
      config_.mapping.ivox_options.nearby_type_ = IVoxType::NearbyType::CENTER;
    } else if (ivox_nearby_type == 6) {
      config_.mapping.ivox_options.nearby_type_ = IVoxType::NearbyType::NEARBY6;
    } else if (ivox_nearby_type == 26) {
      config_.mapping.ivox_options.nearby_type_ =
          IVoxType::NearbyType::NEARBY26;
    } else {
      config_.mapping.ivox_options.nearby_type_ =
          IVoxType::NearbyType::NEARBY18;
    }
  } catch (const rclcpp::ParameterTypeException& e) {
    RCLCPP_ERROR(get_logger(), "Parameter type exception: %s", e.what());
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_logger(), "Exception: %s", e.what());
  }

  if (config_.imu.processor.gravity.norm() > 0.0) {
    const auto& gravity = config_.imu.processor.gravity;
    config_.common.gravity_magnitude = std::hypot(gravity[0], gravity[1],
                                                  gravity[2]);
  }
  config_.imu.processor.gravity_magnitude = config_.common.gravity_magnitude;
  config_.imu.timestamp_offset = config_.sensor.lidar_to_imu_time;
}

void LaserMappingNode::initializeRos2Interfaces() {
  if (config_.publish.debug_state_enabled) {
    debug_state_pub_ = create_publisher<std_msgs::msg::String>(
        "/point_lio/debug_state", 10);
  }

  project_publisher_.configure(this, config_.output_frame, &odom_projector_);

  if (!config_.publish.pcd_save_state_topic.empty()) {
    RCLCPP_INFO(get_logger(), "PCD 保存按定位状态驱动: %s",
                config_.publish.pcd_save_state_topic.c_str());
  } else if (config_.publish.pcd_save_require_lost) {
    if (config_.publish.pcd_save_trigger_topic.empty()) {
      RCLCPP_ERROR(get_logger(),
                   "pcd_save.require_lost 为 true 但 trigger_topic 为空, "
                   "PCD 将不会保存");
    } else {
      RCLCPP_INFO(get_logger(), "PCD 保存等待 LOST 触发: %s",
                  config_.publish.pcd_save_trigger_topic.c_str());
    }
  }

  prior_map_.configure(config_.publish, config_.output_frame, &odom_projector_,
                       this, callback_group_);
  if (!config_.publish.pcd_save_reload_service.empty()) {
    RCLCPP_INFO(get_logger(), "先验地图重载服务: %s",
                config_.publish.pcd_save_reload_service.c_str());
  }

  preprocess_.configure(config_.lidar.preprocess);
  if (config_.lidar.preprocess.self_filter_box.enabled
      && !config_.lidar.preprocess.self_filter_box.frame.empty()) {
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    rclcpp::SubscriptionOptions tf_sub_opts;
    tf_sub_opts.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(
        *tf_buffer_, this, false, tf2_ros::DynamicListenerQoS(),
        tf2_ros::StaticListenerQoS(), tf_sub_opts, tf_sub_opts);
    resolveSelfFilterBoxTf();
  }
  sensors_.configure(this, config_, &processor_, &preprocess_, callback_group_);
}

void LaserMappingNode::resolveSelfFilterBoxTf() {
  if (self_filter_box_tf_ready_ || tf_buffer_ == nullptr
      || !config_.lidar.preprocess.self_filter_box.enabled) {
    return;
  }
  const auto& box = config_.lidar.preprocess.self_filter_box;
  try {
    const auto tf_msg = tf_buffer_->lookupTransform(
        box.frame, config_.output_frame.lidar_frame, tf2::TimePointZero);
    const auto& t = tf_msg.transform.translation;
    const auto& q = tf_msg.transform.rotation;
    Eigen::Quaternionf quat(static_cast<float>(q.w), static_cast<float>(q.x),
                            static_cast<float>(q.y), static_cast<float>(q.z));
    const Eigen::Matrix3f rot = quat.normalized().toRotationMatrix();
    const Eigen::Vector3f trans(static_cast<float>(t.x),
                                static_cast<float>(t.y),
                                static_cast<float>(t.z));
    preprocess_.setSelfFilterBoxTransform(rot, trans);
    self_filter_box_tf_ready_ = true;
    RCLCPP_INFO(get_logger(),
                "Point-LIO 3D 自滤包围盒已就绪: frame='%s' <- '%s', "
                "center=[%.2f, %.2f, %.2f], size=[%.2f, %.2f, %.2f]",
                box.frame.c_str(), config_.output_frame.lidar_frame.c_str(),
                box.center.x(), box.center.y(), box.center.z(), box.size.x(),
                box.size.y(), box.size.z());
  } catch (const tf2::TransformException&) {
  }
}

void LaserMappingNode::processIteration() {
  resolveSelfFilterBoxTf();
  // 定时器以 500 Hz 轮询, 但只有真正处理了新帧才发布输出。
  // 否则没有新帧时也会反复重发同一幅点云与同一条 path:
  // 既占满 CPU (每 2 ms 转换一次全分辨率点云),
  // 又让 path 消息不断累积重复位姿。
  if (!processor_.processIteration()) {
    return;
  }

  publishFrameOutputs();

  if (debug_state_pub_) {
    const auto& s = data_handler_.filter_state;
    std::ostringstream out;
    out << "omg: " << s.omega.transpose() << '\n'
        << "bg:  " << s.bg.transpose() << '\n'
        << "acc: " << s.acc.transpose() << '\n'
        << "ba:  " << s.ba.transpose() << '\n'
        << "vel: " << s.vel.transpose() << '\n'
        << "pos: " << s.pos.transpose() << '\n'
        << "g:   " << s.gravity.transpose();
    std_msgs::msg::String msg;
    msg.data = out.str();
    debug_state_pub_->publish(msg);
  }
}

nav_msgs::msg::Odometry LaserMappingNode::buildOdometry() const {
  nav_msgs::msg::Odometry odom;
  odom.header.frame_id = "camera_init";
  odom.child_frame_id = "body";
  odom.header.stamp = get_ros_time(data_handler_.odom_stamp);

  const auto& state = data_handler_.odom_state;
  odom.pose.pose.position.x = state.pos(0);
  odom.pose.pose.position.y = state.pos(1);
  odom.pose.pose.position.z = state.pos(2);
  Eigen::Quaterniond q(state.rot);
  odom.pose.pose.orientation.x = q.coeffs()[0];
  odom.pose.pose.orientation.y = q.coeffs()[1];
  odom.pose.pose.orientation.z = q.coeffs()[2];
  odom.pose.pose.orientation.w = q.coeffs()[3];
  return odom;
}

void LaserMappingNode::publishFrameOutputs() {
  if (config_.output_frame.z_filter.enabled && prior_map_.active()) {
    odom_projector_.resolve(config_.output_frame, get_logger());
  }
  if (config_.publish.scan_enabled || prior_map_.active()) {
    publishFrameWorld();
  }
  if (!odom_projector_.ready()
      && !odom_projector_.resolve(config_.output_frame, get_logger())) {
    return;
  }
  if (config_.publish.scan_enabled || data_handler_.odometry_valid) {
    project_publisher_.publish(*processor_.currentDownsampledWorld(),
                               buildOdometry(), data_handler_.odometry_valid,
                               get_ros_time(processor_.lidarEndTime()));
  }
}

void LaserMappingNode::publishFrameWorld() {
  if (config_.publish.scan_enabled) {
    frame_publisher_.publishWorld(*processor_.currentDownsampledWorld(),
                                  get_ros_time(processor_.lidarEndTime()));
  }

  prior_map_.update(*processor_.currentDownsampledWorld());
}

LaserMappingNode::~LaserMappingNode() {
  try {
    prior_map_.savePending();
  } catch (...) {
  }
}
