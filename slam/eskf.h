// Lightweight 15-state Error-State Kalman Filter (ESKF) for foreground IMU + Wheel + Visual fusion.
//
// Error state (15): [dtheta(3), dp(3), dv(3), dba(3), dbg(3)]
//   R_true = R * Exp(dtheta), p_true = p + dp, v_true = v + dv,
//   ba_true = ba + dba, bg_true = bg + dbg.
// Conventions match slam/imu.h: z-up metric world, G_down = (0, 0, -9.81),
//   a_w = R * (a_meas - ba) + G_down, T_bi: base_link <- imu.
#ifndef LIGHT_SLAM_ESKF_H
#define LIGHT_SLAM_ESKF_H

#include <deque>
#include <vector>

#include <Eigen/Core>

#include "dataset.h"
#include "geometry.h"
#include "imu.h"

namespace ls {

using Mat15 = Eigen::Matrix<double, 15, 15>;
using Vec15d = Eigen::Matrix<double, 15, 1>;

struct EskfParams {
    double init_sig_r = 0.01;     // rad (~0.57 deg)
    double init_sig_p = 0.02;     // m
    double init_sig_v = 0.10;     // m/s
    double init_sig_ba = 0.10;    // m/s^2
    double init_sig_bg = 0.01;    // rad/s
    double wheel_sigma_v = 0.15;  // m/s forward velocity std
    double wheel_sigma_nh = 0.15; // m/s lateral / vertical non-holonomic std
    double slip_w = 0.30;         // rad/s |wz_wheel - (R_bi * w_imu).z| slip gate (0 = off)
    double chi2_wheel = 12.84;    // 3-DoF Mahalanobis gate for wheel update (0 = off)
    double chi2_vis = 30.0;       // 6-DoF Mahalanobis gate for visual pose update (0 = off)
    double zupt_sigma = 0.03;     // m/s zero-velocity update std
    double chi2_zupt = 12.84;     // 3-DoF Mahalanobis gate for ZUPT (0 = off)
    double acc_n_scale = 1.0;     // multiplier on ImuNoise::acc_n
    double gyr_n_scale = 1.0;     // multiplier on ImuNoise::gyr_n
};

struct Eskf {
    bool valid = false;
    double t = 0.0;
    double last_wheel_t = -1e18;

    Mat3 R = Mat3::Identity();  // R_wb
    Vec3 p = Vec3::Zero();      // p_wb
    Vec3 v = Vec3::Zero();      // v_wb
    Vec3 ba = Vec3::Zero();     // accel bias (body frame)
    Vec3 bg = Vec3::Zero();     // gyro bias (body frame)
    Mat15 P = Mat15::Identity();

    int n_prop = 0;
    int n_wheel_ok = 0;
    int n_wheel_rej = 0;
    int n_vis_ok = 0;
    int n_vis_rej = 0;
    int n_zupt_ok = 0;

    void reset();
    void init(double t0, const SE3 &T_wb, const Vec3 &v0, const Vec3 &ba0, const Vec3 &bg0, const EskfParams &ep);

    // Midpoint IMU propagation over a single sample interval [s0.t, s1.t].
    bool propagate_step(const Vec3 &acc0, const Vec3 &gyr0, const Vec3 &acc1, const Vec3 &gyr1, double dt,
                        const ImuNoise &noise, const EskfParams &ep);

    // Propagate from current filter time `t` to `t_to` over ordered IMU samples,
    // interleaving wheel velocity updates when `odom != nullptr` and `use_wheel` is true.
    bool propagate_to(double t_to, const std::vector<ImuSample> &imu, const ImuNoise &noise, const EskfParams &ep,
                      const std::deque<OdomSample> *odom = nullptr, bool use_wheel = false,
                      const SE3 &T_bi = SE3(), double wscale = 1.0);

    // Measurement updates (Joseph-form covariance update + Mahalanobis chi2 gating).
    bool update_wheel(double vx, double wz, const Vec3 &gyr_meas, const SE3 &T_bi, double wscale, const EskfParams &ep);
    bool update_zupt(const EskfParams &ep);
    bool update_pose(const SE3 &T_wb_meas, double sigma_r_rad, double sigma_p_m, double chi2_gate);

    SE3 pose_wb() const { return SE3(R, p); }
    Vec3 sigma_r_vec() const { return P.block<3, 3>(0, 0).diagonal().cwiseMax(0.0).cwiseSqrt(); }
    Vec3 sigma_p_vec() const { return P.block<3, 3>(3, 3).diagonal().cwiseMax(0.0).cwiseSqrt(); }
    double sigma_r_rms() const { return std::sqrt(std::max(0.0, P.block<3, 3>(0, 0).trace()) / 3.0); }
    double sigma_p_rms() const { return std::sqrt(std::max(0.0, P.block<3, 3>(3, 3).trace()) / 3.0); }

private:
    void inject(const Vec15d &dx);
};

}  // namespace ls

#endif
