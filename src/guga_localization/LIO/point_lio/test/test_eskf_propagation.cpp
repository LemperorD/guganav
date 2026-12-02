#include <cmath>

#include <Eigen/Dense>
#include <gtest/gtest.h>

#include "point_lio/core/ManifoldEskf.h"
#include "point_lio/utilities/common_lib.h"

namespace {

  using M3 = Eigen::Matrix3d;
  using M12 = Eigen::Matrix<double, 12, 12>;
  using M24 = Eigen::Matrix<double, 24, 24>;
  using M24x12 = Eigen::Matrix<double, 24, 12>;

  /// 稠密参考实现: F P F^T + F_w Q F_w^T dt, 用作块写法的对拍.
  M24 denseReference(const State& s, const M24& P, double dt, double q_bg,
                     double q_ba, double q_g, double q_a) {
    M24 F = M24::Identity();
    F.block<3, 3>(0, 0) = Exp(-dt * s.omega);
    F.block<3, 3>(0, 18) = dt * M3::Identity();
    F.block<3, 3>(3, 6) = dt * M3::Identity();
    F.block<3, 3>(6, 0) = -dt * s.rot * Hat(s.acc);
    F.block<3, 3>(6, 15) = dt * M3::Identity();
    F.block<3, 3>(6, 21) = dt * s.rot;

    M24x12 Fw = M24x12::Zero();
    Fw.block<3, 3>(9, 0) = M3::Identity();
    Fw.block<3, 3>(12, 3) = M3::Identity();
    Fw.block<3, 3>(18, 6) = M3::Identity();
    Fw.block<3, 3>(21, 9) = M3::Identity();

    M12 Q = M12::Zero();
    Q.block<3, 3>(0, 0) = q_bg * M3::Identity();
    Q.block<3, 3>(3, 3) = q_ba * M3::Identity();
    Q.block<3, 3>(6, 6) = q_g * M3::Identity();
    Q.block<3, 3>(9, 9) = q_a * M3::Identity();

    return F * P * F.transpose() + Fw * Q * Fw.transpose() * dt;
  }

  /// 稠密且非对称性为零的初始协方差, 保证每个块都参与计算.
  M24 makeDenseSpd() {
    M24 A;
    for (int i = 0; i < 24; ++i) {
      for (int j = 0; j < 24; ++j) {
        A(i, j) = 0.01 * std::sin(0.7 * i + 1.3 * j);
      }
    }
    return A * A.transpose() + 0.1 * M24::Identity();
  }

}  // namespace

TEST(EskfPropagation, BlockwiseMatchesDenseReference) {
  const double q_g = 1000.0;
  const double q_a = 500.0;
  const double q_bg = 1e-4;
  const double q_ba = 1e-4;

  ManifoldEskf eskf;
  eskf.configureProcessNoise(q_g, q_a, q_bg, q_ba);
  eskf.setInitialCovariance(makeDenseSpd());

  // 静止初始化得到重力对齐的加速度; 再用一个 IMU 样本把 omega 推离零,
  // 让 F00 不是单位阵, 五个非零块都能被覆盖.
  ImuInitEstimate estimate;
  estimate.static_count = 100;
  estimate.mean_acc = V3D(0.0, 0.0, 9.81);
  ImuParams imu_params;
  eskf.initState(estimate, imu_params);
  eskf.setStartTime(0.0);

  ImuSample sample;
  sample.timestamp = 0.005;
  sample.measurement.angular_velocity = V3D(0.1, -0.05, 0.2);
  sample.measurement.linear_acceleration = V3D(0.03, -0.02, 1.0);
  ASSERT_TRUE(eskf.imuUpdate(sample, imu_params));

  const State state = eskf.get_x();
  const M24 prior = eskf.getP();
  const double dt = 0.005;
  ASSERT_TRUE(eskf.stateTransform(0.010, state.omega, state.acc));

  const M24 ref = denseReference(state, prior, dt, q_bg, q_ba, q_g, q_a);
  const M24 got = eskf.getP_predict();
  const double scale = ref.cwiseAbs().maxCoeff();
  ASSERT_GT(scale, 1e-6);
  EXPECT_LT((got - ref).cwiseAbs().maxCoeff() / scale, 1e-12);
}

TEST(EskfLidarUpdate, SequentialMatchesBatch) {
  const double sigma2 = 1e-2;
  const M24 P0 = makeDenseSpd();

  for (int m : {1, 3, 10, 50}) {
    Eigen::MatrixXd B = Eigen::MatrixXd::Zero(m, 6);
    Eigen::VectorXd r(m);
    for (int i = 0; i < m; ++i) {
      for (int j = 0; j < 6; ++j) {
        B(i, j) = std::sin(0.3 * i + 1.7 * j + 0.1 * j * j);
      }
      r(i) = 0.1 * std::cos(0.5 * i);
    }

    M24 P_seq = P0;
    Eigen::Matrix<double, 24, 1> dx_seq = Eigen::Matrix<double, 24, 1>::Zero();
    ManifoldEskf::applySequentialLidarUpdate(B, r, sigma2, P_seq, dx_seq);

    // 批量参考: S = H P H^T + R, K = P H^T S^{-1}, Joseph 形式.
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(m, 24);
    H.leftCols(6) = B;
    const Eigen::MatrixXd I24 = Eigen::MatrixXd::Identity(24, 24);
    const Eigen::MatrixXd R = sigma2 * Eigen::MatrixXd::Identity(m, m);
    const Eigen::MatrixXd S = H * P0 * H.transpose() + R;
    const Eigen::MatrixXd K = P0 * H.transpose() * S.inverse();
    const Eigen::Matrix<double, 24, 1> dx_ref = K * r;
    const Eigen::MatrixXd A = I24 - K * H;
    const M24 P_ref = A * P0 * A.transpose() + K * R * K.transpose();

    const double dP = (P_seq - P_ref).cwiseAbs().maxCoeff()
                      / P_ref.cwiseAbs().maxCoeff();
    const double ddx = (dx_seq - dx_ref).cwiseAbs().maxCoeff()
                       / dx_ref.cwiseAbs().maxCoeff();
    EXPECT_LT(dP, 1e-12) << "m=" << m;
    EXPECT_LT(ddx, 1e-10) << "m=" << m;
  }
}

TEST(EskfGravityRefinement, TangentCovariancePreservesRadialNullspace) {
  PointLioParams cfg;
  cfg.filter.gyr_cov_output = 5.0;
  cfg.filter.acc_cov_output = 2.5;
  cfg.filter.b_gyr_cov = 5e-7;
  cfg.filter.b_acc_cov = 5e-7;
  cfg.filter.init_omg_cov = 0.01;
  cfg.filter.init_acc_cov = 0.01;
  cfg.filter.init_b_gyr_cov = 0.001;
  cfg.filter.init_b_acc_cov = 0.001;
  cfg.filter.init_gravity_cov = 1e-4;

  // 15 度倾斜重力, 验证任意方向下切平面投影与传播保持径向零空间.
  const double g_mag = 9.80665;
  const double tilt = 15.0 * M_PI / 180.0;
  const V3D g_vec(0.0, g_mag * std::sin(tilt), -g_mag * std::cos(tilt));
  const V3D g_hat = g_vec.normalized();
  cfg.imu.processor.gravity = g_vec;
  cfg.imu.processor.gravity_magnitude = g_mag;
  cfg.common.gravity_magnitude = g_mag;

  ManifoldEskf eskf;
  eskf.initialize(cfg, nullptr, Eigen::Matrix3d::Identity(), V3D::Zero());
  eskf.set_gravity(g_vec);

  const M24 P0 = eskf.getP();
  // P0 与过程噪声解耦.
  EXPECT_NEAR(P0(18, 18), 0.01, 1e-12);
  EXPECT_NEAR(P0(21, 21), 0.01, 1e-12);
  EXPECT_NEAR(P0(9, 9), 0.001, 1e-12);
  EXPECT_NEAR(P0(12, 12), 0.001, 1e-12);
  // 径向方差为零, 切平面两方向方差为 init_gravity_cov.
  const M3 Pg0 = P0.block<3, 3>(15, 15);
  EXPECT_NEAR((g_hat.transpose() * Pg0 * g_hat)(0, 0), 0.0, 1e-15);
  EXPECT_NEAR(Pg0.trace(), 2.0 * 1e-4, 1e-12);

  eskf.setStartTime(0.0);
  ASSERT_TRUE(eskf.stateTransform(0.05, V3D::Zero(), -g_vec));
  const M24 Pp = eskf.getP_predict();
  // 传播后速度-重力出现非零互协方差, 且沿重力径向仍严格为零.
  const M3 Pvg = Pp.block<3, 3>(6, 15);
  EXPECT_GT(Pvg.norm(), 1e-6);
  EXPECT_LT((g_hat.transpose() * Pp.middleRows<3>(15)).norm(), 1e-14);
}

namespace {

  ImuParams makeSimSpikeParams(int confirm_count = 2) {
    ImuParams params;
    params.acc_norm = 9.81;
    params.processor.gravity_magnitude = 9.81;
    params.processor.gravity = V3D(0.0, 0.0, -9.81);
    params.check_saturation = true;
    params.saturation_acc = 30.0;
    params.saturation_gyro = 35.0;
    params.acc_spike_thresh = 2.8;
    params.acc_spike_max = 20.0;
    params.acc_spike_confirm_count = confirm_count;
    params.measurement_acc_cov = 0.1;
    params.measurement_gyro_cov = 0.1;
    return params;
  }

  void initStationaryEskf(ManifoldEskf& eskf, const ImuParams& params) {
    PointLioParams cfg;
    cfg.imu = params;
    cfg.common.gravity_magnitude = params.processor.gravity_magnitude;
    cfg.filter.gyr_cov_output = 100.0;
    cfg.filter.acc_cov_output = 50.0;
    cfg.filter.b_gyr_cov = 1e-4;
    cfg.filter.b_acc_cov = 1e-4;
    cfg.filter.init_omg_cov = 1.0;
    cfg.filter.init_acc_cov = 1.0;
    cfg.filter.init_b_gyr_cov = 1e-4;
    cfg.filter.init_b_acc_cov = 1e-4;
    cfg.filter.init_gravity_cov = 0.0;
    eskf.initialize(cfg, nullptr, M3::Identity(), V3D::Zero());
    eskf.set_gravity(params.processor.gravity);

    ImuInitEstimate est;
    est.static_count = 100;
    est.mean_acc = V3D(0.0, 0.0, 9.81);
    est.mean_gyr = V3D::Zero();
    eskf.initState(est, params);
    eskf.setStartTime(0.0);
  }

}  // namespace

TEST(EskfImuSpikeFilter, SingleSpikeMasksAccPreservesGyroAndResets) {
  const ImuParams params = makeSimSpikeParams(/*confirm_count=*/2);
  ManifoldEskf eskf;
  initStationaryEskf(eskf, params);

  // 第 1 帧单次高加速度毛刺: 屏蔽加速度通道, 但保留陀螺仪角速度更新.
  ImuSample s1;
  s1.timestamp = 0.005;
  s1.measurement.angular_velocity = V3D(0.0, 0.0, 1.5);
  s1.measurement.linear_acceleration = V3D(24.0, 0.0, 9.81);
  ASSERT_TRUE(eskf.imuUpdate(s1, params));
  EXPECT_GT(eskf.get_x().omega.z(), 0.5);
  EXPECT_NEAR(eskf.get_x().acc.x(), 0.0, 1e-9);

  // 第 2 帧回归常规窗口, 应清零连续异常计数.
  ImuSample s2;
  s2.timestamp = 0.010;
  s2.measurement.angular_velocity = V3D(0.0, 0.0, 1.5);
  s2.measurement.linear_acceleration = V3D(0.0, 0.0, 9.81);
  ASSERT_TRUE(eskf.imuUpdate(s2, params));
  EXPECT_NEAR(eskf.get_x().acc.x(), 0.0, 1e-6);

  // 第 3 帧再次单次毛刺: 计数已被清零, 仍只屏蔽加速度.
  ImuSample s3;
  s3.timestamp = 0.015;
  s3.measurement.angular_velocity = V3D(0.0, 0.0, 1.5);
  s3.measurement.linear_acceleration = V3D(24.0, 0.0, 9.81);
  ASSERT_TRUE(eskf.imuUpdate(s3, params));
  EXPECT_NEAR(eskf.get_x().acc.x(), 0.0, 1e-6);
}

TEST(EskfImuSpikeFilter, ConsecutivePhysicalHighAccPassesAfterConfirm) {
  const ImuParams params = makeSimSpikeParams(/*confirm_count=*/2);
  ManifoldEskf eskf;
  initStationaryEskf(eskf, params);

  // 先来一帧低于下界的异常, 再来一帧高于上界的异常: 方向相反, 都不应放行.
  ImuSample s_low;
  s_low.timestamp = 0.005;
  s_low.measurement.angular_velocity = V3D(0.0, 0.0, 0.8);
  s_low.measurement.linear_acceleration = V3D(0.0, 0.0, 5.0);
  ASSERT_TRUE(eskf.imuUpdate(s_low, params));
  EXPECT_NEAR(eskf.get_x().acc.z(), 9.81, 1e-9);

  ImuSample s_high1;
  s_high1.timestamp = 0.010;
  s_high1.measurement.angular_velocity = V3D(0.0, 0.0, 0.8);
  s_high1.measurement.linear_acceleration = V3D(23.0, 0.0, 9.81);
  ASSERT_TRUE(eskf.imuUpdate(s_high1, params));
  EXPECT_GT(eskf.get_x().omega.z(), 0.5);
  EXPECT_NEAR(eskf.get_x().acc.x(), 0.0, 1e-9);

  // 连续第 2 帧同方向物理大加速度 (|a| ≈ 25.0 < 0.99 * 30): 确认后放行.
  ImuSample s_high2;
  s_high2.timestamp = 0.015;
  s_high2.measurement.angular_velocity = V3D(0.0, 0.0, 0.8);
  s_high2.measurement.linear_acceleration = V3D(23.0, 0.0, 9.81);
  ASSERT_TRUE(eskf.imuUpdate(s_high2, params));
  EXPECT_GT(eskf.get_x().acc.x(), 10.0);
}

TEST(EskfImuSpikeFilter, ConsecutiveLowAccAlwaysMasksWhilePreservingGyro) {
  const ImuParams params = makeSimSpikeParams(/*confirm_count=*/2);

  // 刚体上坡弹跳失重段 (|a| = 5.0 < g - 2.8) 即使连续 5 帧也始终屏蔽加速度,
  // 避免 200Hz IMU 漏采 1ms 着地冲量单向泵入负 v_z; 陀螺仪仍正常更新.
  ManifoldEskf eskf_low;
  initStationaryEskf(eskf_low, params);
  for (int i = 1; i <= 5; ++i) {
    ImuSample s;
    s.timestamp = 0.005 * i;
    s.measurement.angular_velocity = V3D(0.0, 0.0, 1.2);
    s.measurement.linear_acceleration = V3D(0.0, 0.0, 5.0);
    ASSERT_TRUE(eskf_low.imuUpdate(s, params));
  }
  EXPECT_GT(eskf_low.get_x().omega.z(), 0.8);
  EXPECT_NEAR(eskf_low.get_x().acc.z(), 9.81, 1e-9);

  // 刚体碰撞冲量模长远超饱和上限 (80 m/s²), 连续 3
  // 帧也始终屏蔽加速度、保留陀螺.
  ManifoldEskf eskf_high;
  initStationaryEskf(eskf_high, params);
  for (int i = 1; i <= 3; ++i) {
    ImuSample s;
    s.timestamp = 0.005 * i;
    s.measurement.angular_velocity = V3D(0.0, 0.0, -1.0);
    s.measurement.linear_acceleration = V3D(80.0, 0.0, 9.81);
    ASSERT_TRUE(eskf_high.imuUpdate(s, params));
  }
  EXPECT_LT(eskf_high.get_x().omega.z(), -0.6);
  EXPECT_NEAR(eskf_high.get_x().acc.x(), 0.0, 1e-9);
}

TEST(EskfImuSpikeFilter, ZeroConfirmCountAlwaysMasksOutOfWindow) {
  const ImuParams params = makeSimSpikeParams(/*confirm_count=*/0);
  ManifoldEskf eskf;
  initStationaryEskf(eskf, params);

  for (int i = 1; i <= 3; ++i) {
    ImuSample s;
    s.timestamp = 0.005 * i;
    s.measurement.angular_velocity = V3D(0.0, 0.0, 1.0);
    s.measurement.linear_acceleration = V3D(24.0, 0.0, 9.81);
    ASSERT_TRUE(eskf.imuUpdate(s, params));
  }
  EXPECT_GT(eskf.get_x().omega.z(), 0.6);
  EXPECT_NEAR(eskf.get_x().acc.x(), 0.0, 1e-9);
}
