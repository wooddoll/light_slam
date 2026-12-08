// IMU preintegration and the IMU residual between two keyframes (dev_plan M3, TODO M3 step 2).
//
// Ported from vio_test core/include/vio/imu_impl.h (commit 7c6288e, own code): the same
// equations, rewritten on Eigen double (light_slam M0-M5 use OpenCV / Ceres / Eigen only).
// The camera-pose chain rule of vio_test factor_eval is left to the BA (M3 step 4); here the
// residual is in body states.
//
// Conventions
//   body (IMU) frame b, world w. G is what an accelerometer at rest reads, in world:
//   (0, 0, 9.81) for a z-up world. World acceleration a_w = R_wb (a_meas - b_a) - G.
//
// Preintegration (Forster et al. 2017 error-state form, midpoint rotation for the averaged
// acceleration):
//   w = (g_k + g_k+1) / 2 - b_g,  a = (a_k + a_k+1) / 2 - b_a,  R_m = dR Exp(w dt / 2)
//   dp += dv dt + R_m a dt^2 / 2,  dv += R_m a dt,  dR <- dR Exp(w dt)
// with first-order bias Jacobians and the 9x9 covariance of [dtheta, dv, dp].
//
// Residual (15) at body states (R_wb, p, v, b_a, b_g) of i and j:
//   r_theta = Log( (dR Exp(J_R_bg db_g))^T R_i^T R_j )
//   r_v     = R_i^T (v_j - v_i + G dt)               - (dv + J_v_ba db_a + J_v_bg db_g)
//   r_p     = R_i^T (p_j - p_i - v_i dt + G dt^2 / 2) - (dp + J_p_ba db_a + J_p_bg db_g)
//   r_ba    = b_a,j - b_a,i,   r_bg = b_g,j - b_g,i,    db = b_i - (linearization bias)
// whitened by the preintegration covariance (theta, v, p) and the bias random walk over dt.
// Jacobian columns [phi_i, p_i, v_i, ba_i, bg_i, phi_j, p_j, v_j, ba_j, bg_j] for the updates
// R <- R Exp(phi), p <- p + dp, v <- v + dv, b <- b + db. Valid while |db| stays small;
// re-preintegrate with new biases when it does not (VINS: |db_a| > 0.1, |db_g| > 0.01).
#ifndef LIGHT_SLAM_IMU_H
#define LIGHT_SLAM_IMU_H

#include <vector>

#include <Eigen/Core>

#include "dataset.h"
#include "geometry.h"

namespace ls {

using Mat9 = Eigen::Matrix<double, 9, 9>;
using Vec9 = Eigen::Matrix<double, 9, 1>;
using Vec15 = Eigen::Matrix<double, 15, 1>;
using Mat15x30 = Eigen::Matrix<double, 15, 30, Eigen::RowMajor>;

// continuous-time densities
struct ImuNoise {
    double acc_n = 0, gyr_n = 0;  // white noise [m/s^2/sqrt(Hz)], [rad/s/sqrt(Hz)]
    double acc_w = 0, gyr_w = 0;  // bias random walk [m/s^3/sqrt(Hz)], [rad/s^2/sqrt(Hz)]
};

// Defaults: EuRoC ADIS16448 datasheet (open_vins/config/euroc_mav/kalibr_imu_chain.yaml: acc_n
// 2.0e-3, gyr_n 1.6968e-4, acc_w 3.0e-3, gyr_w 1.9393e-5) with the white noise inflated so that the
// covariance is consistent over a keyframe interval (~0.5 s): results/M3/imu_check.md needs x15
// (velocity, position) and about x7 (rotation, Vicon sequences) at 0.5 s, because the error
// is bias-like rather than white. The random walks stay at the datasheet values.
inline ImuNoise imu_noise_default() { return ImuNoise{2.0e-3 * 15.0, 1.6968e-4 * 7.0, 3.0e-3, 1.9393e-5}; }

Mat3 so3_exp(const Vec3 &w);
Vec3 so3_log(const Mat3 &R);  // away from pi
Mat3 so3_jr(const Vec3 &w);
Mat3 so3_jr_inv(const Vec3 &w);

struct ImuPreint {
    double dt = 0;
    Mat3 dR = Mat3::Identity();
    Vec3 dv = Vec3::Zero(), dp = Vec3::Zero();
    Mat3 J_R_bg = Mat3::Zero(), J_v_ba = Mat3::Zero(), J_v_bg = Mat3::Zero(), J_p_ba = Mat3::Zero(), J_p_bg = Mat3::Zero();
    Mat9 cov = Mat9::Zero();   // [dtheta, dv, dp]
    Mat9 Linv = Mat9::Zero();  // L^-1 with cov = L L^T (finalize)
    Vec3 ba = Vec3::Zero(), bg = Vec3::Zero();  // linearization biases
    ImuNoise noise;
    Vec3 acc_prev = Vec3::Zero(), gyr_prev = Vec3::Zero();
    int num_samples = 0;
    bool finalized = false;

    void reset(const Vec3 &ba, const Vec3 &bg, const ImuNoise &n, const Vec3 &acc0, const Vec3 &gyr0);
    void add(const Vec3 &acc, const Vec3 &gyr, double dt);
    bool finalize();  // false if cov is not positive definite (no samples)
};

// Preintegrates the samples between t0 and t1 (end samples linearly interpolated). The samples
// must cover [t0, t1] and be time ordered. Returns false otherwise.
bool preintegrate(const std::vector<ImuSample> &imu, double t0, double t1, const Vec3 &ba, const Vec3 &bg,
                  const ImuNoise &n, ImuPreint *out);

struct ImuState {
    Mat3 R = Mat3::Identity();  // R_wb
    Vec3 p = Vec3::Zero(), v = Vec3::Zero(), ba = Vec3::Zero(), bg = Vec3::Zero();
};

// Whitened residual r and, if J != nullptr, its Jacobian (columns as above). pre must be
// finalized.
void imu_residual(const ImuPreint &pre, const ImuState &si, const ImuState &sj, const Vec3 &G, Vec15 *r, Mat15x30 *J);

}  // namespace ls
#endif
