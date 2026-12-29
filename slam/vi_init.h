// Visual-inertial alignment of a monocular keyframe window (dev_plan 2.5, TODO M3 step 3).
//
// Input: keyframes with up-to-scale camera poses from the visual map, the camera-body
// extrinsic and the IMU samples. Output: gyro bias, metric scale, gravity in the visual world,
// keyframe velocities. The structure follows VINS-Mono initial alignment (Qin, Li, Shen 2018):
//   1. gyro bias: least squares on the rotation residuals Log(dR_ij(b_g)^T R_bi^T R_bj) of
//      consecutive keyframes (first-order J_R_bg), re-preintegrated and repeated;
//   2. velocities, gravity and scale: linear least squares on the preintegrated dv and dp of
//      consecutive keyframes, with body positions p_b = s c + R_wc p_cb (c: visual camera
//      centre, metric lever arm);
//   3. gravity refinement: |G| fixed to g_norm, 2-DoF tangent update, solved again.
// With estimate_ba the refinement also solves the accelerometer bias (first-order J_v_ba, J_p_ba;
// Mur-Artal & Tardos, VI ORB-SLAM 2017). EuRoC (results/M3/vi_init.md): over 10 s windows it
// halves the scale error (p50 1.7 % against 3.4 %), but over 2-4 s it trades against gravity
// (direction p90 up to 30-60 deg). The default keeps b_a = 0 for the first alignment; a later,
// longer window may estimate it. Unconstrained |G| / g_norm and the residuals are the quality checks.
#ifndef LIGHT_SLAM_VI_INIT_H
#define LIGHT_SLAM_VI_INIT_H

#include <vector>

#include "dataset.h"
#include "geometry.h"
#include "imu.h"

namespace ls {

struct ViInitOptions {
    double g_norm = 9.81;
    int bg_iters = 2;             // gyro bias solve / re-preintegrate rounds
    int g_refine_iters = 4;
    bool estimate_ba = false;     // accelerometer bias in the gravity refinement (long windows only)
    double ba_prior_sigma = 0.0;  // > 0: MAP prior on ba (1/sigma * ba = 0) when estimate_ba is true
    double max_g_ratio_err = 0.1; // unconstrained |G| / g_norm within 1 +- this
    double max_bg = 0.2;          // rad/s
    ImuNoise noise = imu_noise_default();
    // static start (M3 step 4c): gravity (accelerometer at rest, visual world) and gyro bias from
    // the IMU mean over a still interval; with them fixed only velocities and scale are solved
    bool g_known = false, bg_known = false;
    Vec3 G_known = Vec3::Zero(), bg0 = Vec3::Zero();
    double bg_prior_sigma = 0.0;  // > 0 (when !bg_known): soft Gaussian prior on bg centered at bg0 (rad/s)
    bool scale_known = false;     // M5: wheel scale immediate initialization
    double scale0 = 1.0;
    bool map_refine = false;      // ORB-SLAM3-style inertial-only MAP refinement over (v, g, log_s, ba, bg)
    bool map_fix_ba = false;      // when map_refine: keep ba=0 fixed (refine v, g, log_s, bg only)
    bool map_hybrid = false;      // when map_refine: ba free if cond >= map_min_cond, else ba=0 fixed
    double map_min_cond = 0.0;    // when map_refine: >0 only refine (or free ba if map_hybrid) when cond >= this
    double map_ba_sigma = 0.15;   // Gaussian prior sigma on ba (m/s^2) in map_refine / check_map
    double map_huber = 0.0;       // > 0: Huber delta on 9-DoF whitened residual + 2% step visual floor in MAP
    bool check_map = false;       // MAP-based vi check starting from (g=+z, s=1, ba=ba0, bg=bg0)
    Vec3 ba0 = Vec3::Zero();      // prior center for ba when check_map (from Local VI-BA)
    int map_iters = 6;
};

struct ViInitKf {
    double t;
    SE3 T_cw;  // visual map pose (arbitrary scale)
};

struct ViInitResult {
    int status = -1;  // 0 ok, -1 too few keyframes / IMU gap, -2 singular, -3 gravity norm, -4 bias, -5 scale <= 0
    Vec3 bg = Vec3::Zero(), ba = Vec3::Zero();
    double scale = 0;            // metric = scale x visual
    Vec3 G = Vec3::Zero();       // gravity (accelerometer at rest) in the visual world, |G| = g_norm
    double g_ratio = 0;          // unconstrained |G| / g_norm before the refinement
    double rot_rms_deg = 0;      // gyro rotation residual after the bias (consecutive keyframes)
    double dv_rms = 0, dp_rms = 0;  // linear residuals of the final solution (m/s, m)
    double cond = 0;             // condition number of the final linear system
    double scale_sig = 0;        // scale standard deviation of the final solve (residual variance x (M^T M)^-1; 0 if scale_known)
    std::vector<Vec3> v;         // world velocities of the keyframes (visual world axes, metric)
    Mat3 R_gw = Mat3::Identity();  // rotates the visual world into a gravity-aligned world (G -> +z)
};

ViInitResult vi_init_align(const std::vector<ViInitKf> &kfs, const SE3 &T_bc, const std::vector<ImuSample> &imu,
                           const ViInitOptions &o);

}  // namespace ls
#endif
