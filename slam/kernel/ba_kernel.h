// M7 own Local BA / pose-only kernels (dev_plan M7: Ceres -> float32 / arena / 1x1 Schur).
//
// The problem is described in double by the bridge (slam/optimizer.cpp builds it with the
// same selection logic as the Ceres path); the solver copies it into arena buffers of the
// compute type T (float = DSP target, double = reference, cfloat = op counting), solves, and
// writes the result back in double.
//
// Model (identical to slam/ba_costs.h so that the Ceres solution is the reference):
//   pose T_cw, update R <- R Exp(dtheta), t <- t + dt, tangent order (dt, dtheta)
//   visual  r = (proj(Xc) - u) * inv_s,  Huber(delta) (Ceres HuberLoss), cost 0.5 sum rho
//           xyz:       Xc = R X + t                         point block 3 (3x3 Schur)
//           invdepth:  Xc = R R_h^T (b / rho - t_h) + t     point block 1 (1x1 scalar Schur),
//                      rho >= rho_min (projected, as the Ceres lower bound)
//   IMU     15-dim preintegration residual (slam/imu.h imu_residual), vb = [v, b_a, b_g]
//   ZUPT    r = w v (Huber), wheel: r = W (R_bic R_cw v - v_pred) (Huber)
// Solver: Levenberg-Marquardt with Ceres' trust-region schedule (initial radius 1e4, damping
// clamp(diag(J^T J), 1e-6, 1e32) / radius on every block, step quality > 1e-3, radius /=
// max(1/3, 1 - (2 rho - 1)^3), function tolerance 1e-6, parameter tolerance 1e-8, 5
// consecutive invalid steps = failure). The linearization is kept across rejected steps (only
// the damped reduction is redone). Points are eliminated (Schur) into a dense reduced system of
// the free pose (6) and velocity/bias (9) blocks, Jacobi-scaled before LDL^T (float32
// conditioning: bias random walk information is ~1e9 against ~1e2 for poses).
// Translation gauge: the solver works around a local origin (first free camera centre) so
// float32 keeps sub-mm resolution far from the world origin (vio_test ba.cpp to_local idea).
#ifndef LIGHT_SLAM_KERNEL_BA_KERNEL_H
#define LIGHT_SLAM_KERNEL_BA_KERNEL_H

#include <cstddef>
#include <vector>

namespace ls {
namespace kern {

struct KCam {
    double R[9], t[3];  // T_cw, row-major R
    int pose_free = 0;
    int vb = -1;  // index into KProblem::vbs or -1
};
struct KVb {
    double x[9];  // v, b_a, b_g
    int free = 0;
    double sigma_ba[3] = {0.0, 0.0, 0.0};  // per-axis marginal std of ba when KOptions::compute_ba_sigma
    bool has_sigma_ba = false;
};
struct KPoint {
    double X[3] = {0, 0, 0};  // xyz mode (world)
    double b[3] = {0, 0, 1};  // invdepth mode: host bearing (normalized, z = 1)
    double rho = 1;           // invdepth mode
    int host = -1;            // invdepth mode: camera index
    double sigma = 0;         // output: sqrt(tr(Hpp^-1)) at convergence (0 if not solved)
};
struct KObs {
    int pt, cam;
    double u, v, inv_s;  // undistorted pixel, 1 / octave scale
    int active = 1;      // 0: removed (outlier pass)
    int right = 0;       // 1: stereo right-camera observation (u, v on the cam0 pinhole, camera = T_rl * cam)
};
struct KImu {
    int ci, cj, vi, vj;
    double dt, dR[9], dv[3], dp[3], JRbg[9], Jvba[9], Jvbg[9], Jpba[9], Jpbg[9], Linv[81], ba[3], bg[3], wa, wg;
    double huber = 0.0;  // <= 0: plain least squares
};
struct KImuRot {
    int ci, cj, vi = -1;  // predecessor vb, only if another factor already uses it
    double dR[9], JRbg[9], W[9], bg[3], huber;
};
struct KZupt {
    int vb;
    double w, huber;  // huber <= 0: plain least squares
};
struct KWheel {
    int cam, vb;
    double Rbic[9], vpred[3], w[3], huber;
};
// Relative body-frame position factor (wheel.rel or 2D LiDAR ICP Hessian RelPoseCost):
//   use_W == 0: r = w * (R_wbi^T (p_j - p_i) - dp)
//   use_W == 1: r = W * (R_wbi^T (p_j - p_i) - dp), where W^T W = anisotropic Hessian Lambda (3x3 row-major)
struct KWheelRel {
    int ci, cj;
    double dp[3], w, huber;
    double W[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
    int use_W = 0;
};

struct KProblem {
    double fx = 0, fy = 0, cx = 0, cy = 0;
    double huber = 0;   // visual Huber delta (sqrt of the chi2 threshold)
    bool spherical = false;
    int point_dim = 3;  // 3 xyz, 1 invdepth
    double rho_min = 1e-6;
    double R_cb[9], t_cb[3], G[3];  // T_cb = T_bc^-1, gravity (IMU factors)
    double R_rl[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1}, t_rl[3] = {0, 0, 0};  // stereo: right <- left camera
    std::vector<KCam> cams;
    std::vector<KVb> vbs;
    std::vector<KPoint> pts;
    std::vector<KObs> obs;  // grouped by point (non-decreasing pt)
    std::vector<KImu> imus;
    std::vector<KImuRot> imu_rots;
    std::vector<KZupt> zupts;
    std::vector<KWheel> wheels;
    std::vector<KWheelRel> wrels;
};

struct KOptions {
    int max_iters = 10;
    double function_tol = 1e-6, gradient_tol = 1e-10, parameter_tol = 1e-8;
    double initial_radius = 1e4;
    int max_invalid = 5;
    double model_stop = 0.0;   // M7-4: early stop when predicted decrease <= model_stop * cost (0 = off)
    long long max_ops = 0;     // M7-4: early stop when estimated BA ops >= max_ops (0 = off)
    bool dogleg = false;       // Powell dogleg trust-region (reuses Schur/LDLT on rejected steps)
    // dogleg trust-region knobs (defaults = shipped behaviour; others only for LS_DL_SHADOW sweeps)
    int dl_init = 0;           // initial radius: 0 = max(1, |gn|), 1 = 0.1 |gn|, 2 = dl_init_radius
    double dl_init_radius = 1.0;
    double dl_grow = 3.0;      // rho > 0.75: delta = max(delta, dl_grow * |step|)
    int dl_rej_raise = 2;      // consecutive rejects before raising mu_gn and refactoring (0 = never)
    double dl_mu_floor = 1e-3; // mu_gn after a reject-raise is at least this
    bool dl_trace = false;     // per-iteration line on stderr
    bool dl_full = false;      // full-space trust region (points inside delta; Ceres-style) instead of camera-only
    bool compute_ba_sigma = false;  // extract per-free-vb marginal std of ba from reduced Hessian LDL^T
};

struct KResult {
    double cost0 = 0, cost1 = 0;
    int iterations = 0, successful = 0, invalid = 0;
    bool usable = false;
    const char *message = "";
    size_t arena_bytes = 0;  // peak total arena use of this call (including obs)
    size_t idm_bytes = 0;    // peak IDM working set excluding read-only obs (DMA-streamed obs)
    int n_dim = 0;           // reduced system size
    // dogleg diagnostics: factorizations, steps GN/blend/SD, accepted GN/other, rejects rho<0,
    // rejects with point step > camera step, first step rejected, mu raises
    int dl[10] = {};
};

// T: float | double | cfloat. Solves in place (cams/vbs/pts written back on success).
template <class T>
KResult ba_solve(KProblem &prob, const KOptions &opt);

// pose-only (frame tracking): one T_cw, fixed world points, optional pose prior
struct KPoseObs {
    double X[3];
    double u, v, inv_s;
    int active = 1;
    bool bearing_only = false;
    bool right = false;  // stereo right-camera observation (KObs.right)
};
struct KPosePrior {
    double R[9], c[3];  // prior rotation and camera centre
    double wr = 0, wp = 0;  // 1/sigma_r, 1/sigma_p (0: no prior)
};
struct KPoseProblem {
    double fx = 0, fy = 0, cx = 0, cy = 0, huber = 0;
    bool spherical = false;
    double R[9], t[3];
    double R_rl[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1}, t_rl[3] = {0, 0, 0};
    std::vector<KPoseObs> obs;
    KPosePrior prior;
};
template <class T>
KResult pose_solve(KPoseProblem &prob, const KOptions &opt);

// test hooks (tests/test_m7): one factor of P evaluated at the problem's state, in T, written
// as double. Jacobians in the camera tangent (dt, dtheta) like slam/ba_costs.h.
//   vis:   r[2], Jt[12] (target pose), Jh[12] (host pose, invdepth), Jp[2 * point_dim]; false if behind
//   imu:   r[15], J[15 * 30] row-major, columns [pose_i 6, vb_i 9, pose_j 6, vb_j 9]
//   wheel: r[3], J[3 * 15] row-major, columns [pose 6, vb 9]
template <class T>
bool ba_eval_vis(const KProblem &P, int obs, double *r, double *Jt, double *Jh, double *Jp);
template <class T>
void ba_eval_imu(const KProblem &P, int f, double *r, double *J);
// imu_rot: r[3], J[3 * 21], columns [pose_i 6, vb_i 9, pose_j 6]
template <class T>
void ba_eval_imu_rot(const KProblem &P, int f, double *r, double *J);
template <class T>
void ba_eval_wheel(const KProblem &P, int f, double *r, double *J);
//   wrel:  r[3], J[3 * 12] row-major, columns [pose_i 6, pose_j 6]
template <class T>
void ba_eval_wrel(const KProblem &P, int f, double *r, double *J);

// last-call statistics (for timing.csv / reports)
struct KStats {
    size_t arena_peak = 0;  // over the process
};
KStats &kstats();

}  // namespace kern
}  // namespace ls
#endif
