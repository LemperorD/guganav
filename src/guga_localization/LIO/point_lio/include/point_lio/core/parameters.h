/**
 * @file parameters.h
 * @brief Point-LIO 参数结构声明和工具函数
 *
 * 配置参数从 YAML 文件通过 ROS2 参数系统读取，写入 PointLioParams。
 * 参数通过 readParameters() 函数解析，涵盖:
 * - LiDAR 配置 (类型、线数、扫描频率)
 * - IMU 配置 (协方差、饱和值)
 * - 建图配置 (滤波分辨率、iVox 网格、FOV)
 * - 外参标定 (LiDAR→IMU 变换)
 * - 发布配置 (里程计、点云、TF)
 * - 先验 PCD 地图
 *
 * 该文件遵循编码规范 **模式 B** (对象式封装，参见 docs/编码规范.md)
 */

#pragma once

#include <cmath>
#include <string>
#include <vector>

#include <ivox/ivox3d.h>

#include "point_lio/utilities/preprocess.h"

namespace rclcpp {
  class Node;
}

// 选择 iVox 节点类型: PHC (Plane-Histogram-Coplanarity) 或 DEFAULT
// #define IVOX_NODE_TYPE_PHC

#ifdef IVOX_NODE_TYPE_PHC
using IVoxType = faster_lio::IVox<3, faster_lio::IVoxNodeType::PHC, PointType>;
#else
/// @brief 使用默认 iVox 节点类型的增量体素地图类型
using IVoxType =
    faster_lio::IVox<3, faster_lio::IVoxNodeType::DEFAULT, PointType>;
#endif

struct MappingParams {
  bool publish_odometry_without_downsample{false};
  int init_map_size{100};
  double filter_size_surf{0.5};
  double filter_size_map{0.5};
  float det_range{300.0F};
  IVoxType::Options ivox_options;
};

struct CommonParams {
  double gravity_magnitude{9.81};
};

struct FilterParams {
  double acc_cov_input{0.1};
  double gyr_cov_input{0.1};
  double gyr_cov_output{0.1};
  double acc_cov_output{0.1};
  double b_gyr_cov{0.0001};
  double b_acc_cov{0.0001};
  // 初始协方差 P0 (量纲 [x]^2), 与过程噪声功率谱密度 Qc ([x]^2/s) 解耦.
  double init_omg_cov{0.01};
  double init_acc_cov{0.01};
  double init_b_gyr_cov{0.001};
  double init_b_acc_cov{0.001};
  // 重力初始协方差 (投影到与重力垂直的二维切平面, Q_g = 0 常值在线微调; 0
  // 冻结).
  double init_gravity_cov{1e-4};
};

struct ImuProcessorParams {
  Eigen::Vector3d gravity{Eigen::Vector3d::Zero()};
  Eigen::Vector3d gravity_init{0.0, 0.0, -9.81};
  double gravity_magnitude{9.81};
};

struct ImuParams {
  ImuProcessorParams processor;
  double timestamp_offset{0.0};
  bool check_saturation{true};
  double saturation_acc{3.0};
  double saturation_gyro{35.0};
  double acc_norm{1.0};
  /// 比力模长下界余量 (m/s²): 低于 g - 该值时始终屏蔽加速度通道 (保留陀螺更新),
  /// <=0 关闭。轮式地面车出现 |a| < g - 阈值 属于仿真起步坏点或刚体弹跳失重
  /// (200Hz 点采样 IMU 易漏采 1ms 着地冲量, 放行会单向泵入负 v_z)。
  double acc_spike_thresh{0.0};
  /// 比力模长常规上界 (m/s²): 超过该值进入高加速度毛刺门控; <=0 关闭。
  double acc_spike_max{0.0};
  /// 连续高加速度确认帧数 (仅作用于超过 acc_spike_max 且未触及饱和上限的样本,
  /// 陀螺仪始终保留更新): >=2 滤单帧/短时尖峰并放行连续真实大加速度,
  /// <=0 超上限即屏蔽加速度量测。
  int acc_spike_confirm_count{2};
  double measurement_acc_cov{0.1};
  double measurement_gyro_cov{0.1};

  /// 六面标定结果 (scripts/imu_calib): 是否启用固定零偏与标度修正。
  bool calib_enable{false};
  /// 修正关系 a_true = acc_correction * (a_meas - acc_bias)，acc_bias 单位
  /// m/s^2，acc_correction 无单位。默认单位矩阵表示不修正。
  Eigen::Matrix3d acc_correction{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d acc_bias{Eigen::Vector3d::Zero()};
  /// 陀螺零偏，单位 rad/s。
  Eigen::Vector3d gyro_bias{Eigen::Vector3d::Zero()};
};

struct PublishParams {
  bool path_enabled{true};
  bool scan_enabled{true};
  bool debug_state_enabled{false};
  bool pcd_save_enabled{false};
  int pcd_save_interval{-1};
  /// 非空时保存到该绝对路径；为空时沿用 PCD/scans_<时间戳>.pcd
  std::string pcd_save_path;
  /// 为 true 时只有 trigger_topic 收到 true 后才开始保存 (导航模式配 GICP LOST)
  bool pcd_save_require_lost{false};
  std::string pcd_save_trigger_topic;
  /// 非空时按定位状态驱动 PCD 保存: 0=INITIAL, 1=FINE, 2=SUSPECT, 3=LOST。
  /// SUSPECT 开始累积, LOST 写盘并请求重载, FINE 清空缓存。置空则退回
  /// require_lost。
  std::string pcd_save_state_topic;
  /// 先验地图重载服务 (std_srvs/Trigger), PCD 写盘完成后调用, 置空则不重载
  std::string pcd_save_reload_service;
  /// SUSPECT/LOST 状态累计达到该秒数后增量更新地图并重载 (首次 LOST 仍立即覆盖)
  double pcd_save_suspect_build_delay_sec{3.0};
};

struct SensorParams {
  std::string lidar_topic{"/livox/lidar"};
  std::string imu_topic{"/livox/imu"};
  std::vector<double> extrinsic_t;
  std::vector<double> extrinsic_r;
  double lidar_to_imu_time{0.0};
};

struct LidarParams {
  PreprocessParams preprocess;
  int lidar_type{AVIA};
  double lidar_time_interval{0.1};
  double point_covariance{0.1};
  double match_threshold{81.0};
  float plane_threshold{0.05F};
};

/**
 * @brief odom 系 registered_scan 的 Z 向带通滤波参数
 *
 * 阈值使用 odom 坐标, 不是雷达局部坐标。仅过滤项目约定的 registered_scan,
 * 不影响 Point-LIO 的原始点云和内部建图。
 */
struct ScanZFilterParams {
  bool enabled{false};
  double min_z{-0.2};
  double max_z{1.0};
};

/**
 * @brief 项目约定输出 (原 loam_interface 承担的职责)
 *
 * Point-LIO 自身输出在 camera_init (初始 IMU body 姿态) 下, 而项目其他节点
 * 统一使用与底盘对齐的 odom 系。这个结构描述 body/安装变换与输出话题名。
 */
struct OutputFrameParams {
  std::string odom_frame{"odom"};
  std::string lidar_frame{"front_mid360"};
  std::string base_frame{"base_footprint"};
  std::string registered_scan_topic{"registered_scan"};
  std::string lidar_odometry_topic{"lidar_odometry"};
  ScanZFilterParams z_filter;
  /// Point-LIO 的 camera_init/body 到 base 的显式变换。
  std::vector<double> body_to_base_t;
  std::vector<double> body_to_base_r;
};

struct PointLioParams {
  CommonParams common;
  MappingParams mapping;
  FilterParams filter;
  PublishParams publish;
  SensorParams sensor;
  LidarParams lidar;
  ImuParams imu;
  OutputFrameParams output_frame;
};

// ==================== 函数声明 ====================

/**
 * @brief 解析所有 ROS2 节点参数
 *
 * 从 YAML 配置文件读取参数，若参数不存在则使用默认值。
 * 参数直接写入各模块的参数结构。
 *
 * @param n ROS2 节点共享指针
 * @return 完整的只读配置值
 */
[[nodiscard]] PointLioParams readParameters(rclcpp::Node* n);

/**
 * @brief SO(3) → ZYX 欧拉角
 * @param orient SO(3) 旋转
 * @return 3维欧拉角 [roll, pitch, yaw] (rad)
 */
