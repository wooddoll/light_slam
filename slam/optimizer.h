// Ceres optimization (dev_plan 2.4.4, M1): pose-only for frames and the covisibility local BA.
//
// Residual: reprojection error in undistorted pixels, whitened by the octave scale
// (sigma = scale^octave px), Huber loss (delta^2 = 5.991, chi2 2 DoF 95 %).
//
// Local BA point parameterizations (ba.point = xyz | invdepth):
//   xyz       3 parameters per point
//   invdepth  1/d along the bearing of a host keyframe, the host chosen among the FREE
//             keyframes observing the point (finest octave, then oldest). The host observation
//             is exact by construction; every other observation, free or fixed, is a residual.
//             A fixed host would turn its ray into a hard constraint (vio_test E8 M6 lesson).
// Two passes: solve, drop observations with error > outlier_px * scale^octave (or behind the
// camera), solve again; dropped observations are removed from the map. A divergence guard
// rejects the whole update (BaParams::guard_*).
#ifndef LIGHT_SLAM_OPTIMIZER_H
#define LIGHT_SLAM_OPTIMIZER_H

#include <string>
#include <vector>

#include "camera.h"
#include "dataset.h"
#include "frame.h"
#include <cstdio>

#include "imu.h"
#include "map.h"

namespace ls {

struct BaParams {
    std::string point = "xyz";   // xyz | invdepth
    int max_free = 15;           // free covisible keyframes besides the current one
    int max_fixed = 20;          // fixed keyframes (all their observations of local points)
    int max_pts = 0;             // M5: > 0 caps local_ba points for O(1) runtime in repeated visits
    double outlier_px = 3.0;     // level-0 pixels, scaled by the octave
    // Experimental opt-in (default 0): scales spherical BA (1) or BA+pose (2) inv_s by quantized
    // radial density r = d(theta_d)/d(theta) while keeping outlier chi2 gates unscaled.
    // Known issues / why OFF by default (OpenLORIS Mono s0 14 seqs, 2027-01-01):
    //  1) Scalar r down-weights both radial and tangential axes equally; true isotropic raw-pixel
    //     noise has radial std 1/r (noisier) and tangential std 1/t (tighter, t = theta_d/sin(theta) > 1),
    //     so scalar r under-weights the tangential axis too.
    //  2) Quantized to 0.1 steps ([0.3, 1.0]) so ba_kernel's 64-entry os_lut never overflows.
    //  3) On 13 non-home1-3 seqs rwt=1 improved ATE6_SE3 (10.34->9.52 cm), RPE5 (4.96->4.12%),
    //     |ln s| (0.0352->0.0289), loops (25->30, FA 0%), and rwt=1 + outlier_px=2.2 reached
    //     8.77 cm / RPE5 3.74%; however, home1-3 regressed sharply (rwt=1: ATE6_SE3 15.2->41.6 cm,
    //     scale 1.204; rwt=2 and rwt=1+out22: reset 0->1), and ms50 rose (10.39->11.56 ms).
    int kb4_radial_weight = 0;   // 0: off, 1: BA outer radial weight r=d(theta_d)/d(theta), 2: BA+pose
    int iters1 = 5, iters2 = 10;
    double huber2 = 5.991;
    // divergence guard (dev_plan 0, principle 1): the update is rejected (map left unchanged)
    // if the cost is not finite or grew, or a free keyframe moved more than guard_move x its
    // median scene depth or rotated more than guard_rot_deg
    double guard_move = 0.3, guard_rot_deg = 10.0;
    // M7 solver: ceres (reference, default) | f64 | f32 | f32c (own kernel, slam/kernel/: double,
    // float32, float32 with per-phase op counting)
    std::string kernel = "ceres";
    // M7-4 early stop options (default 0 = off): model_stop stops LM when predicted cost decrease
    // <= model_stop * cost; max_ops stops LM when estimated ops reach budget.
    double model_stop = 0.0;
    long long max_ops = 0;
    // M7-9: cull low-obs points whose Schur uncertainty sqrt(tr(Hpp^-1)) exceeds this (m, 0 = off)
    double cull_sigma = 0.0;
    // M7-11b: spatially balanced 8x6 grid cap on BA points (0 = off)
    int max_pts_grid = 0;
    // dev_plan 2.10: interleave Middle & Far before Close within each 8x6 grid cell (needs ba.max_pts_grid > 0)
    bool grid_depth_bal = false;
    bool grid_valid_roi = false;  // fit the 8x6 grid to the valid circular camera-mask bounds
    // Powell Dogleg trust-region solver (reuses Schur/LDLT on rejected steps; default off = LM)
    int dogleg = 0;  // 1 = camera-space trust region, 2 = full-space (points inside the radius)
    // Screen invdepth host KF by current reprojection error to mp->X (prevents outlier host poisoning)
    bool inv_host_fix = false;
};

// IMU factors in the local BA (M3 step 4, after the visual-inertial alignment): every free
// keyframe with an IMU state is tied to its time predecessor (added as a fixed block when it is
// outside the window, ORB-SLAM3 style) if the gap is <= max_dt and the samples cover it. The
// preintegration is redone at the predecessor's current biases each BA. Velocity / bias blocks
// [v, b_a, b_g] of fixed keyframes are constant. G: gravity of the aligned world.
struct ImuBa {
    const std::vector<ImuSample> *imu = nullptr;
    std::vector<KeyFrame *> chain;  // good keyframes in time (id) order
    SE3 T_bc;
    Vec3 G = Vec3(0, 0, 9.81);
    ImuNoise noise;
    double acc_dt_k = 0.0;    // > 0: scale acc_n by (1 + acc_dt_k * dt) per IMU factor
    double acc_gap_k = 0.0;   // > 0: scale acc_n by (1 + acc_gap_k) only on first IMU factor after a gap
    double bnd_wa_k = 1.0;    // > 1: relax ba random-walk weight wa /= bnd_wa_k on fixed-predecessor boundary factor
    double imu_huber = 0.0;   // > 0: Huber loss delta on 15-DoF IMU preintegration factors (0 = L2)
    double max_dt = 1.0;
    int temporal_kfs = 0;     // > 0: scope IMU factors to contiguous temporal chain from cur_kf (max KFs incl. cur_kf)
    int temporal_mode = 0;    // 0 = hybrid free (T_chain + covis), 1 = pure temporal free (covis fixed), 2 = legacy free + IMU scope only
    double cull_bridge_s = 0.0, cull_bridge_imu_dt = 0.0, last_real_imu_t = 0.0;
    bool cull_bridge_rot_only = false;
    double recovery_since = 0.0, recovery_until = 0.0;  // runtime gate timestamps for shadow telemetry
    FILE *recovery_holdout = nullptr;
    double zupt_sigma = 0;    // > 0: zero-velocity prior (m/s) on free keyframes marked still
    double zupt_huber = 0.0;  // > 0: Huber loss on ZeroVelCost
    int max_fixed = -1;       // >= 0: cap fixed_kfs in local_ba (e.g. 1 = gauge anchor only, no scale lock)
    bool use_wheel = false;   // M5: wheel odometry + non-holonomic soft velocity constraint
    SE3 T_bi;                 // base_link <- imu
    double wheel_sigma_v = 0.05;
    double wheel_sigma_nh = 0.05;
    double wheel_huber = 2.0;
    double wheel_scale = 1.0;
    // wheel.rel: wheel-gyro relative position factor on IMU-linked keyframe pairs (kernel BA only),
    // sigma = rel_sigma0 + rel_sigma_k * path length
    const std::vector<OdomSample> *odom = nullptr;
    bool wheel_rel = false;
    double wheel_rel_sigma0 = 0.02;
    double wheel_rel_sigma_k = 0.03;
    bool wheel_rel_adapt = false;    // dev_plan 2.10: slip gate + rotation/slip-adaptive sigma on wheel.rel
    double wheel_rel_rot_k = 0.08;   // extra sigma per radian of rotation (m/rad) when wheel_rel_adapt
    double wheel_slip_w = 0.3;       // max |wz_wheel - wz_gyro| (rad/s) slip gate for wheel_rel_adapt
    int wheel_rel_span = 0;          // > 1: add 1 slip-free multi-hop wheel.rel per free KF up to this many KFs back
    double wheel_rel_span_m = 0.0;   // > 0: distance-targeted slip-free multi-hop wheel.rel (m; overrides hop count)
    double wheel_rel_span_max_rot = 0.0;  // > 0: max cumulative gyro rotation (rad) along multi-hop wheel.rel chain
    double wheel_rel_aniso_lat = 0.0;     // > 0: anisotropic body-frame W; lateral sigma multiplier (0 = legacy isotropic)
    double wheel_rel_aniso_z = 1.0;       // vertical (z) sigma multiplier when wheel_rel_aniso_lat > 0
    double wheel_rel_aniso_rot_k = 0.0;   // extra lateral sigma per rot_rad * max(dist, 0.25) when anisotropic
    // 2D LiDAR anisotropic Hessian RelPoseCost between consecutive KFs (kernel BA only, dev_plan 2.7)
    bool use_lidar2d_ba = false;
    double lidar2d_ba_sigma = 0.05;
    double lidar2d_ba_huber = 2.0;
    double lidar2d_ba_span_m = 0.0;        // > 0: distance-targeted multi-hop span (m, <=2.5 s) for 2D LiDAR BA (0 = adjacent only)
    double lidar2d_ba_span_max_rot = 0.52; // > 0: max rotation (rad) along multi-hop 2D LiDAR BA span (0 = unlimited)
};

struct BaStats {
    int n_free = 0, n_fixed = 0, n_points = 0, n_obs = 0, n_outliers = 0, n_imu = 0;
    int n_imu_gap = 0;  // free keyframes whose IMU factor was dropped because the predecessor gap > max_dt
    int n_imu_gap_chain = 0;    // gap directly breaks the contiguous temporal chain backwards from cur_kf
    int n_imu_gap_recent = 0;   // gap on a free KF with cur_kf->t - kj->t <= 5.0 s
    int n_imu_gap_old = 0;      // gap on a free KF with cur_kf->t - kj->t > 5.0 s
    int n_imu_old_fac = 0;      // added IMU factor on a free KF with cur_kf->t - kj->t > 5.0 s
    int n_imu_bnd = 0;          // added IMU factor whose predecessor ki is fixed (outside free window)
    int n_imu_bnd_old = 0;      // fixed-predecessor IMU factor with cur_kf->t - ki->t > 5.0 s
    int n_imu_cull_bridge = 0, n_imu_cull_uncovered = 0;
    int n_imu_cull_rot = 0;
    double cost0 = 0, cost1 = 0;
    double scale_ratio = 1.0;  // free keyframe chain length after / before (scale change by this BA)
    double ba_std = -1.0;       // norm of per-axis free-KF accelerometer-bias standard deviation
    bool rejected = false;
    std::string reject_reason;
};

// pose-only Gauss-Newton on the frame's matches; marks outliers in f.outlier and returns the
// inlier count
// prior on the frame pose (M3 step 5b: IMU-predicted pose); sigma_r rad, sigma_p m (camera centre)
struct PosePrior {
    SE3 T_cw;
    double sigma_r = 0, sigma_p = 0;
};
int optimize_pose(Frame &f, const PinholeCamera &cam, const Pyramid &pyr, double huber2 = 5.991, const PosePrior *prior = nullptr,
                  int passes = 2);

// M7: solver of optimize_pose (ceres | f64 | f32 | f32c), process-wide (single-threaded run)
void set_pose_kernel(const std::string &k);
// stereo.ba: keypoints with depth (Features::kpr) add a right-camera residual in the own-kernel
// local BA and pose-only solves (T_rl: right <- left camera); the Ceres paths ignore it
void set_stereo(bool on, const SE3 &T_rl);
void set_stereo_ba_max_depth(double max_z);  // <=0: no cutoff; >0: add right kpr residual only when depth <= max_z
void set_stereo_ba_weight_depth(double w_z);  // <=0: uniform weight; >0: multiply kpr inv_s by min(1, w_z / depth)
void set_kb4_radial_weight(int mode);         // 0: off, 1: BA outer radial weight r=d(theta_d)/d(theta), 2: BA+pose

// M7 own-kernel counters, accumulated until the caller resets them (per frame in System)
struct KernelStats {
    long ba_iters = 0, pose_iters = 0, pose_calls = 0;
    int ba_dim = 0;
    size_t ba_arena = 0, ba_idm = 0;
};
KernelStats &kernel_stats();

// 6-DoF body pose covariance (M6): Gauss-Newton (J^T J)^-1 over final inliers, mapped to
// world-frame body pose [dp_wb (m^2), dtheta_wb (rad^2)] using T_bc. Returns false if singular
// or fewer than 6 inliers.
using Mat6 = Eigen::Matrix<double, 6, 6>;
bool compute_pose_cov(const Frame &f, const PinholeCamera &cam, const Pyramid &pyr, const PosePrior *prior, Mat6 *cov_wb);
// 6-DoF worst-axis pose std improvement factor sqrt(lambda_max(cov_cur) / lambda_max(cov_pot))
// when adding untracked keypoints `extra_kps` at depth `d_med` to the current tracked inliers.
double pose_cov_gain(const Frame &f, const PinholeCamera &cam, const Pyramid &pyr,
                     const std::vector<int> &extra_kps, double d_med);

// covisibility local BA around kf (free: kf + best covisible up to max_free; fixed: other
// keyframes observing the local points, up to max_fixed by shared count)
BaStats local_ba(Map &map, KeyFrame *kf, const PinholeCamera &cam, const Pyramid &pyr, const BaParams &p, const ImuBa *imu = nullptr);

// BA over the given keyframes (all free except fixed_first) and all their points (init)
BaStats global_ba(Map &map, const std::vector<KeyFrame *> &kfs, const PinholeCamera &cam, const Pyramid &pyr, const BaParams &p,
                  int iters);

// Lock-free value-copied snapshot for async / delayed Full Global BA (dev_plan 2.8, loop.gba).
struct GbaKf {
    long id = -1;
    double t = 0.0;
    SE3 T_cw;         // initial pose (PG-aligned) -> updated in-place by solver
    SE3 T_cw_orig;    // original map pose at snapshot time
    double median_depth = 1.0;
    bool fixed = false;
};

struct GbaPt {
    long id = -1;
    Vec3 X = Vec3::Zero();  // initial 3D point (PG-aligned) -> updated in-place by solver
};

struct GbaObs {
    int kf_idx = -1;
    int pt_idx = -1;
    Vec2 uv = Vec2::Zero();
    double inv_s = 1.0;
};

struct GbaSnapshot {
    int map_no = -1;
    int epoch = 0;
    double launch_t = 0.0;
    double ready_t = 0.0;
    SE3 T_wb_kf0_pg;  // PG pose of oldest KF (reference for map -> odom)
    std::vector<GbaKf> kfs;
    std::vector<GbaPt> pts;
    std::vector<GbaObs> obs;
};

// Solve a value-copied Full Global BA snapshot.
// kernel: "f32" (own matrix-free Schur-PCG float32, DSP target) | "f64" (own double) | "ceres" (SPARSE_SCHUR).
BaStats solve_snapshot_gba(GbaSnapshot *snap, const PinholeCamera &cam, double huber2, int max_iters,
                           double prior_r_deg = 2.0, double prior_p_m = 0.5, const std::string &kernel = "f32",
                           int cam_dof = 6);

}  // namespace ls
#endif
