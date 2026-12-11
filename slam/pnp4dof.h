// Gravity-aligned 2-point 4-DoF PnP RANSAC with competitive hypothesis testing
// (dev_plan 2.6, M4).
//
// Algorithm adapted from vio_test core/src/pnp.cpp (up2pt_real, vio_pnp_ransac_up,
// commit 7c6288e), ported to light_slam Eigen/SE3/optimize_pose types with mandatory
// positive-depth verification and optional 2D spatial spread gating.
#ifndef LIGHT_SLAM_PNP4DOF_H
#define LIGHT_SLAM_PNP4DOF_H

#include <cstdint>
#include <utility>
#include <vector>

#include "camera.h"
#include "geometry.h"
#include "map.h"
#include "orb_features.h"

namespace ls {

struct Pnp4Options {
    double reproj_px = 4.0;      // inlier threshold in pixels (converted to bearing angle via focal)
    int min_iter = 50;
    int max_iter = 400;
    int rival_iter = 200;        // outlier-only rival hypothesis search iterations (0 = off)
    double confidence = 0.9999;
    int min_inliers = 20;
    double min_ratio = 0.1;      // minimum inliers / matches
    double rival_ratio = 2.0;    // reject if rival_inliers * rival_ratio > best_inliers
    double rival_rot_deg = 10.0; // poses differing by more than this rotation ...
    double rival_dist = 0.5;     // ... or this camera-center distance (m) are distinct hypotheses
    double tilt_sigma_deg = 0.5; // IMU tilt uncertainty for RANSAC hypothesis scoring
    double max_tilt_deg = 2.0;   // maximum tilt error after 6-DoF refinement
    double min_spread_px = 0.0;  // minimum 2D inlier spread (sqrt(var_x + var_y) in px; 0 = off)
    bool refine = true;
};

struct Pnp4Result {
    bool ok = false;
    int reject_reason = 0;  // 0: ok, 1: min_inliers, 2: min_ratio, 3: rival, 4: refine, 5: tilt, 6: spread
    SE3 T_cw;
    std::vector<std::pair<int, MapPoint *>> inliers;
    int best_support = 0;
    int rival_inliers = 0;
    double tilt_err_deg = 0.0;
    double spread_px = 0.0;
};

// Minimal 2-point gravity-aligned 4-DoF PnP solver.
// Given 2 unit camera bearings f0, f1, corresponding world 3D points X0, X1 (z-up world),
// and unit world +z expressed in the camera frame up_c = R_cw * e_z, returns 0..2 solutions
// (T_cw with R_cw * e_z == up_c).
int solve_p2p_up(const Vec3 &f0, const Vec3 &X0, const Vec3 &f1, const Vec3 &X1,
                 const Vec3 &up_c, SE3 out[2]);

// Gravity-aligned 2-point 4-DoF PnP RANSAC with outlier-only competitive hypothesis testing,
// 6-DoF pose-only refinement, positive-depth check, tilt gate, and optional spatial spread gate.
// Deterministic for a given rng_seed.
Pnp4Result solve_pnp_4dof(const Features &f, const std::vector<std::pair<int, MapPoint *>> &matches,
                          const PinholeCamera &cam, const Pyramid &pyr, const Vec3 &up_c,
                          const Pnp4Options &opt, uint64_t rng_seed);

}  // namespace ls
#endif
