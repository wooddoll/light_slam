// Matrix-free Streaming Schur + Schur-Jacobi PCG Global BA kernel (dev_plan 2.8, loop.gba).
//
// Zero Ceres / Eigen / OpenCV dependencies. Designed for low-priority background execution
// on DDR buffers with O(N_kf + N_pt + N_obs) memory (no dense or sparse H_cc allocation).
//
// Formulation matches slam/ba_costs.h & slam/kernel/ba_kernel.cpp:
//   - Pose T_cw = (R, t), right update R <- R Exp(dtheta), t <- t + dt, tangent (dt, dtheta)
//   - Visual reprojection residual with Ceres-style Huber loss
//   - Soft PosePriorCost on free cameras to preserve metric scale & gravity from 4-DoF PG
//   - LM trust-region solved via Matrix-Free Schur Complement + 6x6 Block-Jacobi PCG
#ifndef LIGHT_SLAM_KERNEL_GBA_KERNEL_H
#define LIGHT_SLAM_KERNEL_GBA_KERNEL_H

#include <cstddef>
#include <vector>

namespace ls {
namespace kern {

struct KGbaCam {
    double R[9];      // T_cw rotation (row-major), updated in-place
    double t[3];      // T_cw translation, updated in-place
    double Rp[9];     // prior rotation (row-major)
    double cp[3];     // prior camera center (-Rp^T tp)
    int fixed = 0;    // 1 = gauge-fixed
};

struct KGbaPt {
    double X[3];      // 3D world point, updated in-place
};

struct KGbaObs {
    int cam = -1;     // index into KGbaProblem::cams
    int pt = -1;      // index into KGbaProblem::pts (must be grouped / sorted by pt)
    double u = 0.0, v = 0.0, inv_s = 1.0;
};

struct KGbaProblem {
    double fx = 0.0, fy = 0.0, cx = 0.0, cy = 0.0;
    double huber = 2.44765;  // sqrt(5.991)
    bool spherical = false;
    double prior_wr = 0.0;   // 1 / sigma_r (rad), 0 = off
    double prior_wp = 0.0;   // 1 / sigma_p (m), 0 = off
    std::vector<KGbaCam> cams;
    std::vector<KGbaPt> pts;
    std::vector<KGbaObs> obs;
};

struct KGbaOptions {
    int max_iters = 10;
    int max_pcg_iters = 50;
    double pcg_tol = 1e-3;
    double function_tol = 1e-5;
    double initial_radius = 1e4;
    int max_invalid = 5;
    int cam_dof = 6;         // 6 = full 6-DoF SE(3) | 4 = gravity-aligned 4-DoF (t_xyz, world yaw)
};

struct KGbaResult {
    double cost0 = 0.0, cost1 = 0.0;
    int iterations = 0, successful = 0, pcg_iters_total = 0;
    bool usable = false;
    const char *message = "";
    size_t work_bytes = 0;   // total DDR working buffer bytes
    size_t idm_bytes = 0;    // camera-block working set bytes (D_schur + PCG vectors)
};

// T: float (DSP target) | double (reference). Solves in place.
template <class T>
KGbaResult gba_solve(KGbaProblem &prob, const KGbaOptions &opt);

}  // namespace kern
}  // namespace ls
#endif
