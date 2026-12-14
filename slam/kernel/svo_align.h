// SVO-style coarse-to-fine Inverse Compositional Sparse Image Alignment (float32, zero OpenCV/Ceres).
// Aligns 4x4 mean-normalized patches of known 3D map points jointly over 6-DoF relative pose T_cr
// (ref -> cur) to recover pose through heavy motion blur where independent 2D KLT tracks drop out.
#ifndef LIGHT_SLAM_KERNEL_SVO_ALIGN_H
#define LIGHT_SLAM_KERNEL_SVO_ALIGN_H

#include "kernel/klt_kernel.h"

namespace ls {
namespace kern {

struct SvoPoint {
    float Xr[3] = {0, 0, 0};  // 3D point in reference camera frame (Xr[2] > 0)
    float ur = 0, vr = 0;     // level-0 distorted pixel in reference image
    float Jd[4] = {0, 0, 0, 0};  // 2x2 row-major d(u_d, v_d) / d(x_n, y_n) at Xr
};

struct SvoAlignOptions {
    int max_level = 3;         // coarsest pyramid level (clamped to pyr.n_levels - 1)
    int min_level = 1;         // finest pyramid level (1 skips blur-degraded level 0)
    int max_iters = 10;        // max IC-GN iterations per level
    float huber = 0.08f;       // Huber threshold on mean-normalized intensity residual
    float min_mean = 5.0f;     // skip dark/saturated patches with mean < min_mean
    int min_valid_pts = 15;    // minimum valid patches required for a usable solution
    float eps = 1e-4f;         // step norm convergence threshold
    // Optional weak pose prior around (R_prior, t_prior) to prevent depth/translation drift under heavy blur
    bool use_prior = false;
    double R_prior[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    double t_prior[3] = {0, 0, 0};
    float prior_wt = 15.0f;    // weight on translation error (m) in photometric-residual units
    float prior_wr = 15.0f;    // weight on rotation error (rad) in photometric-residual units
};

struct SvoAlignResult {
    bool ok = false;
    int valid_pts = 0;
    int iters = 0;
    float rmse0 = 0.0f;
    float rmse1 = 0.0f;
};

// Projection callback: maps 3D camera point Xc[3] (Xc[2] > 0) to level-0 distorted pixel (u, v).
using SvoProjFn = void (*)(const void *ctx, const float Xc[3], float *u, float *v);

// Coarse-to-fine IC sparse image alignment.
// R_cr (row-major 3x3) and t_cr (3) are updated in place on success.
SvoAlignResult svo_align_pose(const KltPyr &ref_pyr, const KltPyr &cur_pyr, const SvoPoint *pts, int n_pts,
                              SvoProjFn proj_fn, const void *proj_ctx, double R_cr[9], double t_cr[3],
                              const SvoAlignOptions &opt);

}  // namespace kern
}  // namespace ls
#endif
