// Ported from vio_test core/src/pnp.cpp (commit 7c6288e, Lambda Twist P3P, Persson & Nordberg 2018).
// Pure C++17 standalone 6-DoF P3P + MSAC RANSAC kernel (zero OpenCV / zero Eigen dependency).
#ifndef LIGHT_SLAM_KERNEL_PNP_KERNEL_H
#define LIGHT_SLAM_KERNEL_PNP_KERNEL_H

#include <cstdint>

namespace ls {
namespace kern {

// Minimal 3-point Persson & Nordberg Lambda Twist P3P solver.
// y[3][3]: 3 unit camera bearings; x[3][3]: 3 world 3D points.
// Outputs up to 4 candidate world-to-camera poses (R_cw row-major 3x3, t_cw 3).
int p3p_lambda_twist(const double y[3][3], const double x[3][3], double R[4][9], double t[4][3]);

struct PnpObs {
    double X[3];   // world 3D point
    double u, v;   // undistorted pinhole pixel
};

struct PnpParams {
    double fx = 0, fy = 0, cx = 0, cy = 0;
    double reproj_px = 4.0;
    double min_depth = 0.05;
    int max_iters = 200;
    int min_inliers = 15;
    uint64_t rng_seed = 0x123456789ABCDEF0ULL;
};

// Deterministic 6-DoF Lambda Twist P3P + MSAC RANSAC.
// Outputs best R_cw (row-major 9), t_cw (3), and inlier flags (size n, 0/1).
// Returns number of inliers (0 if failed or < min_inliers).
int pnp_ransac_6dof(const PnpObs *obs, int n, const PnpParams &p, double R_cw[9], double t_cw[3], uint8_t *inliers);

}  // namespace kern
}  // namespace ls

#endif
