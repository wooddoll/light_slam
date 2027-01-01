// M7 unit tests: factor hooks, pose_solve, ba_solve (xyz, invdepth, visual+IMU) vs Ceres,
// float32 vs float64, cfloat opcount, and Arena allocator.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <random>
#include <utility>
#include <vector>

#include <ceres/ceres.h>

#include "ba_costs.h"
#include "camera.h"
#include "imu.h"
#include "kernel/arena.h"
#include "kernel/ba_kernel.h"
#include "kernel/gba_kernel.h"
#include "optimizer.h"
#include "orb_features.h"
#include "matcher.h"
#include "kernel/feat_kernel.h"
#include "kernel/klt_kernel.h"
#include "kernel/svo_align.h"
#include "kernel/opcount.h"
#include "kernel/pnp_kernel.h"
#include "kernel/real.h"

using namespace ls;

static int fails = 0;
#define EXPECT(c)                                                                              \
    do {                                                                                      \
        if (!(c)) std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c), fails++; \
    } while (0)

namespace {

PinholeCamera make_cam()
{
    Camera c;
    c.model = CamModel::Radtan;
    c.width = 752;
    c.height = 480;
    c.fx = 450.0;
    c.fy = 450.0;
    c.cx = 376.0;
    c.cy = 240.0;
    c.T_bc[0] = c.T_bc[5] = c.T_bc[10] = c.T_bc[15] = 1.0;
    PinholeCamera cam;
    cam.init(c);
    return cam;
}

void put_mat(const Mat3 &M, double *d)
{
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++) d[3 * r + c] = M(r, c);
}

Mat3 get_mat(const double *d)
{
    Mat3 M;
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++) M(r, c) = d[3 * r + c];
    return M;
}

kern::KCam make_kcam(const SE3 &T_cw, int free_pose, int vb = -1)
{
    kern::KCam c;
    put_mat(T_cw.R, c.R);
    for (int i = 0; i < 3; i++) c.t[i] = T_cw.t[i];
    c.pose_free = free_pose;
    c.vb = vb;
    return c;
}

SE3 kcam_to_se3(const kern::KCam &c)
{
    SE3 T(get_mat(c.R), Vec3(c.t[0], c.t[1], c.t[2]));
    T.orthonormalize();
    return T;
}

SE3 pose_to_se3(const double *R_arr, const double *t_arr)
{
    SE3 T(get_mat(R_arr), Vec3(t_arr[0], t_arr[1], t_arr[2]));
    T.orthonormalize();
    return T;
}

double rot_diff(const Mat3 &A, const Mat3 &B)
{
    return so3_log(A.transpose() * B).norm();
}

double max_err_abs_rel(const double *a, const double *b, int n)
{
    double m = 0.0;
    for (int i = 0; i < n; i++) {
        const double e = std::abs(a[i] - b[i]) / std::max(1.0, std::abs(b[i]));
        if (e > m) m = e;
    }
    return m;
}

double max_err_f32_f64(const double *f, const double *d, int n)
{
    double m = 0.0;
    for (int i = 0; i < n; i++) {
        const double scale = std::abs(d[i]) > 1e-6 ? std::abs(d[i]) : 1.0;
        const double e = std::abs(f[i] - d[i]) / scale;
        if (e > m) m = e;
    }
    return m;
}

ceres::Solver::Options ceres_opts(bool schur, int max_iters = 10)
{
    ceres::Solver::Options o;
    o.linear_solver_type = schur ? ceres::DENSE_SCHUR : ceres::DENSE_QR;
    o.max_num_iterations = max_iters;
    o.num_threads = 1;
    o.minimizer_progress_to_stdout = false;
    o.logging_type = ceres::SILENT;
    return o;
}

// Synthetic smooth IMU trajectory
const Vec3 kG(0.0, 0.0, 9.81);
const Vec3 kTrajBa(0.04, -0.03, 0.06), kTrajBg(0.008, -0.006, 0.004);
const Vec3 kOmega(0.08, -0.10, 0.05);
const Mat3 kR0 = so3_exp(Vec3(0.08, -0.05, 0.12));

Mat3 traj_R(double t) { return kR0 * so3_exp(kOmega * t); }
Vec3 traj_p(double t) { return Vec3(0.6 * std::sin(1.2 * t), 0.35 * std::cos(0.9 * t), 0.15 * t * t); }
Vec3 traj_v(double t) { return Vec3(0.6 * 1.2 * std::cos(1.2 * t), -0.35 * 0.9 * std::sin(0.9 * t), 0.30 * t); }
Vec3 traj_a(double t) { return Vec3(-0.6 * 1.44 * std::sin(1.2 * t), -0.35 * 0.81 * std::cos(0.9 * t), 0.30); }

std::vector<ImuSample> gen_imu(double t0, double t1, double rate_hz, const Vec3 &ba, const Vec3 &bg)
{
    std::vector<ImuSample> out;
    const double dt = 1.0 / rate_hz;
    for (double t = t0; t <= t1 + 1e-12; t += dt) {
        ImuSample s;
        s.t = t;
        const Vec3 acc = traj_R(t).transpose() * (traj_a(t) + kG) + ba;
        const Vec3 gyr = kOmega + bg;
        for (int k = 0; k < 3; k++) s.acc[k] = acc[k], s.gyr[k] = gyr[k];
        out.push_back(s);
    }
    return out;
}

kern::KImu fill_kimu(int ci, int cj, int vi, int vj, const ImuPreint &pre)
{
    kern::KImu f;
    f.ci = ci, f.cj = cj, f.vi = vi, f.vj = vj;
    f.dt = pre.dt;
    put_mat(pre.dR, f.dR);
    put_mat(pre.J_R_bg, f.JRbg);
    put_mat(pre.J_v_ba, f.Jvba);
    put_mat(pre.J_v_bg, f.Jvbg);
    put_mat(pre.J_p_ba, f.Jpba);
    put_mat(pre.J_p_bg, f.Jpbg);
    for (int c = 0; c < 3; c++) {
        f.dv[c] = pre.dv[c];
        f.dp[c] = pre.dp[c];
        f.ba[c] = pre.ba[c];
        f.bg[c] = pre.bg[c];
    }
    for (int r = 0; r < 9; r++)
        for (int c = 0; c < 9; c++) f.Linv[9 * r + c] = pre.Linv(r, c);
    f.wa = 1.0 / (pre.noise.acc_w * std::sqrt(pre.dt));
    f.wg = 1.0 / (pre.noise.gyr_w * std::sqrt(pre.dt));
    return f;
}

// ----------------------------------------------------------------------------
// 1. Factor hooks vs Ceres cost functions
// ----------------------------------------------------------------------------
void test_factor_hooks()
{
    const PinholeCamera cam = make_cam();
    std::mt19937 rng(101);
    std::uniform_real_distribution<double> U(-1.0, 1.0);
    std::uniform_real_distribution<double> Uz(2.0, 8.0);
    const double inv_s = 1.0 / 1.2;

    // 1a. xyz visual
    double max_xyz_d = 0.0, max_xyz_f = 0.0;
    for (int trial = 0; trial < 20; trial++) {
        const SE3 T_cw(so3_exp(Vec3(0.4 * U(rng), 0.4 * U(rng), 0.4 * U(rng))), Vec3(U(rng), U(rng), U(rng)));
        const Vec3 Xc(1.5 * U(rng), 1.0 * U(rng), Uz(rng));
        const Vec3 Xw = T_cw.inv() * Xc;
        const Vec2 u = cam.project(Xc) + Vec2(2.5 * U(rng), 2.5 * U(rng));

        kern::KProblem P;
        P.fx = cam.fx, P.fy = cam.fy, P.cx = cam.cx, P.cy = cam.cy, P.point_dim = 3;
        P.cams.push_back(make_kcam(T_cw, 1));
        kern::KPoint kp;
        for (int k = 0; k < 3; k++) kp.X[k] = Xw[k];
        P.pts.push_back(kp);
        P.obs.push_back({0, 0, u.x(), u.y(), inv_s, 1});

        double r_d[2], Jt_d[12], Jp_d[6];
        double r_f[2], Jt_f[12], Jp_f[6];
        EXPECT(kern::ba_eval_vis<double>(P, 0, r_d, Jt_d, nullptr, Jp_d));
        EXPECT(kern::ba_eval_vis<float>(P, 0, r_f, Jt_f, nullptr, Jp_f));

        ba::PoseBlock pb;
        pb.set(T_cw);
        double X_arr[3] = {Xw.x(), Xw.y(), Xw.z()};
        ba::ReprojXYZ cost(ba::Proj(u, inv_s, cam));
        double r_c[2], J0_c[14], J1_c[6];
        const double *x[2] = {pb.x, X_arr};
        double *J[2] = {J0_c, J1_c};
        EXPECT(cost.Evaluate(x, r_c, J));

        double Jt_c[12];
        for (int i = 0; i < 2; i++)
            for (int k = 0; k < 6; k++) Jt_c[6 * i + k] = J0_c[7 * i + k];

        max_xyz_d = std::max(max_xyz_d, max_err_abs_rel(r_d, r_c, 2));
        max_xyz_d = std::max(max_xyz_d, max_err_abs_rel(Jt_d, Jt_c, 12));
        max_xyz_d = std::max(max_xyz_d, max_err_abs_rel(Jp_d, J1_c, 6));
        max_xyz_f = std::max(max_xyz_f, max_err_abs_rel(r_f, r_d, 2));
        max_xyz_f = std::max(max_xyz_f, max_err_f32_f64(Jt_f, Jt_d, 12));
        max_xyz_f = std::max(max_xyz_f, max_err_f32_f64(Jp_f, Jp_d, 6));
    }
    EXPECT(max_xyz_d < 1e-9);
    EXPECT(max_xyz_f < 1e-3);
    std::printf("1a hook_vis_xyz: max_err_f64_vs_ceres=%.2e, max_rel_f32_vs_f64=%.2e\n", max_xyz_d, max_xyz_f);

    // 1b. invdepth visual
    double max_inv_d = 0.0, max_inv_f = 0.0;
    for (int trial = 0; trial < 20; trial++) {
        const SE3 T_h(so3_exp(Vec3(0.3 * U(rng), 0.3 * U(rng), 0.3 * U(rng))), Vec3(0.5 * U(rng), 0.5 * U(rng), 0.5 * U(rng)));
        const SE3 T_t(so3_exp(Vec3(0.3 * U(rng), 0.3 * U(rng), 0.3 * U(rng))), Vec3(0.5 * U(rng) + 0.3, 0.5 * U(rng), 0.5 * U(rng)));
        const Vec3 b(0.3 * U(rng), 0.25 * U(rng), 1.0);
        const double rho = 1.0 / Uz(rng);
        const Vec3 Xw = T_h.inv() * Vec3(b / rho);
        const Vec3 Xc = T_t * Xw;
        if (Xc.z() < 1.0) continue;
        const Vec2 u = cam.project(Xc) + Vec2(2.0 * U(rng), 2.0 * U(rng));

        kern::KProblem P;
        P.fx = cam.fx, P.fy = cam.fy, P.cx = cam.cx, P.cy = cam.cy, P.point_dim = 1;
        P.cams.push_back(make_kcam(T_h, 1));
        P.cams.push_back(make_kcam(T_t, 1));
        kern::KPoint kp;
        for (int k = 0; k < 3; k++) kp.b[k] = b[k];
        kp.rho = rho;
        kp.host = 0;
        P.pts.push_back(kp);
        P.obs.push_back({0, 1, u.x(), u.y(), inv_s, 1});

        double r_d[2], Jt_d[12], Jh_d[12], Jp_d[2];
        double r_f[2], Jt_f[12], Jh_f[12], Jp_f[2];
        EXPECT(kern::ba_eval_vis<double>(P, 0, r_d, Jt_d, Jh_d, Jp_d));
        EXPECT(kern::ba_eval_vis<float>(P, 0, r_f, Jt_f, Jh_f, Jp_f));

        ba::PoseBlock pbh, pbt;
        pbh.set(T_h), pbt.set(T_t);
        double rho_arr[1] = {rho};
        ba::ReprojInvDepth cost(ba::Proj(u, inv_s, cam), b);
        double r_c[2], Jh_c7[14], Jt_c7[14], Jrho_c[2];
        const double *x[3] = {pbh.x, pbt.x, rho_arr};
        double *J[3] = {Jh_c7, Jt_c7, Jrho_c};
        EXPECT(cost.Evaluate(x, r_c, J));

        double Jh_c[12], Jt_c[12];
        for (int i = 0; i < 2; i++) {
            for (int k = 0; k < 6; k++) {
                Jh_c[6 * i + k] = Jh_c7[7 * i + k];
                Jt_c[6 * i + k] = Jt_c7[7 * i + k];
            }
        }
        max_inv_d = std::max(max_inv_d, max_err_abs_rel(r_d, r_c, 2));
        max_inv_d = std::max(max_inv_d, max_err_abs_rel(Jh_d, Jh_c, 12));
        max_inv_d = std::max(max_inv_d, max_err_abs_rel(Jt_d, Jt_c, 12));
        max_inv_d = std::max(max_inv_d, max_err_abs_rel(Jp_d, Jrho_c, 2));

        max_inv_f = std::max(max_inv_f, max_err_abs_rel(r_f, r_d, 2));
        max_inv_f = std::max(max_inv_f, max_err_f32_f64(Jh_f, Jh_d, 12));
        max_inv_f = std::max(max_inv_f, max_err_f32_f64(Jt_f, Jt_d, 12));
        max_inv_f = std::max(max_inv_f, max_err_f32_f64(Jp_f, Jp_d, 2));
    }
    EXPECT(max_inv_d < 1e-9);
    EXPECT(max_inv_f < 1e-3);
    std::printf("1b hook_vis_inv: max_err_f64_vs_ceres=%.2e, max_rel_f32_vs_f64=%.2e\n", max_inv_d, max_inv_f);

    // 1d. stereo right observation (xyz; invdepth on its host): central differences
    {
        const SE3 T_rl(so3_exp(Vec3(0.01, -0.02, 0.005)), Vec3(-0.11, 0.002, 0.001));
        auto set_rl = [&](kern::KProblem &P) {
            put_mat(T_rl.R, P.R_rl);
            for (int k = 0; k < 3; k++) P.t_rl[k] = T_rl.t[k];
        };
        auto pert_cam = [](kern::KCam &c, int k, double h) {
            if (k < 3) {
                c.t[k] += h;
                return;
            }
            Mat3 R;
            for (int a = 0; a < 3; a++)
                for (int b = 0; b < 3; b++) R(a, b) = c.R[3 * a + b];
            Vec3 w = Vec3::Zero();
            w[k - 3] = h;
            put_mat(Mat3(R * so3_exp(w)), c.R);
        };
        double max_st = 0.0;
        const double h = 1e-6;
        for (int trial = 0; trial < 20; trial++) {
            const SE3 T_cw(so3_exp(Vec3(0.4 * U(rng), 0.4 * U(rng), 0.4 * U(rng))), Vec3(U(rng), U(rng), U(rng)));
            const Vec3 Xc(1.5 * U(rng), 1.0 * U(rng), Uz(rng));
            const Vec3 Xw = T_cw.inv() * Xc;
            const Vec2 u = cam.project(T_rl * Xc) + Vec2(2.5 * U(rng), 2.5 * U(rng));
            kern::KProblem P;
            P.fx = cam.fx, P.fy = cam.fy, P.cx = cam.cx, P.cy = cam.cy, P.point_dim = 3;
            set_rl(P);
            P.cams.push_back(make_kcam(T_cw, 1));
            kern::KPoint kp;
            for (int k = 0; k < 3; k++) kp.X[k] = Xw[k];
            P.pts.push_back(kp);
            kern::KObs o{0, 0, u.x(), u.y(), inv_s, 1};
            o.right = 1;
            P.obs.push_back(o);
            double r[2], Jt[12], Jp[6], rp[2], rm[2], J[12], Jq[6];
            EXPECT(kern::ba_eval_vis<double>(P, 0, r, Jt, nullptr, Jp));
            const Vec2 r_ref = (cam.project(T_rl * Xc) - u) * inv_s;
            max_st = std::max(max_st, std::abs(r[0] - r_ref.x()) + std::abs(r[1] - r_ref.y()));
            for (int k = 0; k < 6; k++) {
                kern::KProblem Pp = P, Pm = P;
                pert_cam(Pp.cams[0], k, h), pert_cam(Pm.cams[0], k, -h);
                kern::ba_eval_vis<double>(Pp, 0, rp, J, nullptr, Jq);
                kern::ba_eval_vis<double>(Pm, 0, rm, J, nullptr, Jq);
                for (int i = 0; i < 2; i++) max_st = std::max(max_st, std::abs((rp[i] - rm[i]) / (2 * h) - Jt[6 * i + k]) / std::max(1.0, std::abs(Jt[6 * i + k])));
            }
            for (int k = 0; k < 3; k++) {
                kern::KProblem Pp = P, Pm = P;
                Pp.pts[0].X[k] += h, Pm.pts[0].X[k] -= h;
                kern::ba_eval_vis<double>(Pp, 0, rp, J, nullptr, Jq);
                kern::ba_eval_vis<double>(Pm, 0, rm, J, nullptr, Jq);
                for (int i = 0; i < 2; i++) max_st = std::max(max_st, std::abs((rp[i] - rm[i]) / (2 * h) - Jp[3 * i + k]) / std::max(1.0, std::abs(Jp[3 * i + k])));
            }
            // invdepth: the host's own right observation depends on rho only
            const double rho = 1.0 / Xc.z();
            kern::KProblem Q;
            Q.fx = cam.fx, Q.fy = cam.fy, Q.cx = cam.cx, Q.cy = cam.cy, Q.point_dim = 1;
            set_rl(Q);
            Q.cams.push_back(make_kcam(T_cw, 1));
            kern::KPoint kq;
            for (int k = 0; k < 3; k++) kq.b[k] = Xc[k] / Xc.z();
            kq.rho = rho, kq.host = 0;
            Q.pts.push_back(kq);
            Q.obs.push_back(o);
            double Jh[12], Jr[2];
            EXPECT(kern::ba_eval_vis<double>(Q, 0, r, Jt, Jh, Jr));
            max_st = std::max(max_st, std::abs(r[0] - r_ref.x()) + std::abs(r[1] - r_ref.y()));
            for (int k = 0; k < 12; k++) max_st = std::max(max_st, std::abs(Jt[k]) + std::abs(Jh[k]));
            const double hr = 1e-7;
            kern::KProblem Qp = Q, Qm = Q;
            Qp.pts[0].rho += hr, Qm.pts[0].rho -= hr;
            kern::ba_eval_vis<double>(Qp, 0, rp, J, Jh, Jq);
            kern::ba_eval_vis<double>(Qm, 0, rm, J, Jh, Jq);
            for (int i = 0; i < 2; i++) max_st = std::max(max_st, std::abs((rp[i] - rm[i]) / (2 * hr) - Jr[i]) / std::max(1.0, std::abs(Jr[i])));
        }
        EXPECT(max_st < 1e-4);
        std::printf("1s hook_vis_right: max_err=%.2e\n", max_st);
    }

    // 1c. IMU hook vs ImuCost
    {
        const auto imu_samples = gen_imu(0.0, 0.7, 200.0, kTrajBa, kTrajBg);
        ImuPreint pre;
        EXPECT(preintegrate(imu_samples, 0.05, 0.55, kTrajBa, kTrajBg, imu_noise_default(), &pre));
        const SE3 T_bc(so3_exp(Vec3(1.2, -0.3, 0.25)), Vec3(0.05, -0.02, 0.03));
        const SE3 T_cb = T_bc.inv();

        // True body states at t=0.05 and t=0.55, then perturbed slightly
        const SE3 Twb_i(traj_R(0.05) * so3_exp(Vec3(0.015, -0.02, 0.01)), traj_p(0.05) + Vec3(0.02, -0.01, 0.015));
        const SE3 Twb_j(traj_R(0.55) * so3_exp(Vec3(-0.01, 0.02, -0.015)), traj_p(0.55) + Vec3(-0.015, 0.02, -0.01));
        const SE3 Tcw_i = (Twb_i * T_bc).inv();
        const SE3 Tcw_j = (Twb_j * T_bc).inv();

        const Vec3 vi = traj_v(0.05) + Vec3(0.04, -0.03, 0.02);
        const Vec3 vj = traj_v(0.55) + Vec3(-0.03, 0.05, -0.04);
        const Vec3 bai = kTrajBa + Vec3(0.005, -0.003, 0.004);
        const Vec3 bgi = kTrajBg + Vec3(-0.001, 0.002, -0.001);
        const Vec3 baj = kTrajBa + Vec3(-0.004, 0.005, -0.002);
        const Vec3 bgj = kTrajBg + Vec3(0.0015, -0.001, 0.002);

        kern::KProblem P;
        put_mat(T_cb.R, P.R_cb);
        for (int k = 0; k < 3; k++) P.t_cb[k] = T_cb.t[k], P.G[k] = kG[k];
        P.cams.push_back(make_kcam(Tcw_i, 1, 0));
        P.cams.push_back(make_kcam(Tcw_j, 1, 1));

        kern::KVb v0, v1;
        v0.free = 1, v1.free = 1;
        for (int k = 0; k < 3; k++) {
            v0.x[k] = vi[k], v0.x[3 + k] = bai[k], v0.x[6 + k] = bgi[k];
            v1.x[k] = vj[k], v1.x[3 + k] = baj[k], v1.x[6 + k] = bgj[k];
        }
        P.vbs.push_back(v0);
        P.vbs.push_back(v1);
        P.imus.push_back(fill_kimu(0, 1, 0, 1, pre));

        double r_d[15], J_d[15 * 30], r_f[15], J_f[15 * 30];
        kern::ba_eval_imu<double>(P, 0, r_d, J_d);
        kern::ba_eval_imu<float>(P, 0, r_f, J_f);

        ba::PoseBlock pbi, pbj;
        pbi.set(Tcw_i), pbj.set(Tcw_j);
        ba::ImuCost cost(pre, T_bc, kG);
        double r_c[15], Jp0[15 * 7], Jv0[15 * 9], Jp1[15 * 7], Jv1[15 * 9];
        const double *x[4] = {pbi.x, v0.x, pbj.x, v1.x};
        double *J[4] = {Jp0, Jv0, Jp1, Jv1};
        EXPECT(cost.Evaluate(x, r_c, J));

        double J_c[15 * 30];
        for (int i = 0; i < 15; i++) {
            for (int k = 0; k < 6; k++) J_c[30 * i + k] = Jp0[7 * i + k], J_c[30 * i + 15 + k] = Jp1[7 * i + k];
            for (int k = 0; k < 9; k++) J_c[30 * i + 6 + k] = Jv0[9 * i + k], J_c[30 * i + 21 + k] = Jv1[9 * i + k];
        }

        const double max_imu_d = std::max(max_err_abs_rel(r_d, r_c, 15), max_err_abs_rel(J_d, J_c, 15 * 30));
        const double max_imu_f = std::max(max_err_f32_f64(r_f, r_d, 15), max_err_f32_f64(J_f, J_d, 15 * 30));
        EXPECT(max_imu_d < 1e-9);
        EXPECT(max_imu_f < 1e-3);
        std::printf("1c hook_imu: max_err_f64_vs_ceres=%.2e, max_rel_f32_vs_f64=%.2e\n", max_imu_d, max_imu_f);

        kern::KImuRot rot;
        rot.ci = 0, rot.cj = 1, rot.vi = 0, rot.huber = 0;
        put_mat(pre.dR, rot.dR), put_mat(pre.J_R_bg, rot.JRbg), put_mat(pre.Linv.topLeftCorner<3, 3>(), rot.W);
        for (int k = 0; k < 3; k++) rot.bg[k] = pre.bg[k];
        P.imu_rots.push_back(rot);
        double rr[3], Jr[3 * 21], rf[3], Jrf[3 * 21], expected[3 * 21];
        kern::ba_eval_imu_rot<double>(P, 0, rr, Jr);
        kern::ba_eval_imu_rot<float>(P, 0, rf, Jrf);
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 21; j++) expected[21 * i + j] = J_c[30 * i + j];
        EXPECT(max_err_abs_rel(rr, r_c, 3) < 1e-9);
        EXPECT(max_err_abs_rel(Jr, expected, 3 * 21) < 1e-9);
        EXPECT(max_err_f32_f64(rf, rr, 3) < 1e-3);
        EXPECT(max_err_f32_f64(Jrf, Jr, 3 * 21) < 1e-3);

        // A bridge without a pre-existing vb block uses the bias frozen at integration.
        P.imu_rots.front().vi = -1;
        P.vbs.clear();
        kern::ba_eval_imu_rot<double>(P, 0, rr, Jr);
        const Vec3 raw = so3_log(pre.dR.transpose() * Twb_i.R.transpose() * Twb_j.R);
        const Vec3 weighted = pre.Linv.topLeftCorner<3, 3>() * raw;
        EXPECT(max_err_abs_rel(rr, weighted.data(), 3) < 1e-9);
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 21; j++)
                if (j < 3 || (j >= 6 && j < 18)) EXPECT(Jr[21 * i + j] == 0);

        P.imus.clear();
        P.cams[0].pose_free = 0;
        const auto initial = P;
        for (int dogleg : {0, 1, 2}) {
            P = initial;
            kern::KOptions opt;
            opt.dogleg = dogleg != 0;
            opt.dl_full = dogleg == 2;
            const auto solved = kern::ba_solve<double>(P, opt);
            EXPECT(solved.usable && solved.cost1 < solved.cost0 * 1e-6);
            EXPECT((kcam_to_se3(P.cams[1]).center() - kcam_to_se3(initial.cams[1]).center()).norm() < 1e-10);
        }
    }

    // 1d. Wheel hook vs WheelVelCost
    {
        const SE3 T_bi(so3_exp(Vec3(0.05, -0.04, 1.5)), Vec3(0.12, -0.08, 0.25));
        const SE3 T_bc(so3_exp(Vec3(-1.4, 0.1, -0.2)), Vec3(0.03, 0.02, -0.01));
        const SE3 T_cw(so3_exp(Vec3(0.2, -0.3, 0.5)), Vec3(1.2, -0.5, 0.3));
        const double vx = 0.85, wz = -0.35, sv = 0.05, snh = 0.02;

        kern::KProblem P;
        P.cams.push_back(make_kcam(T_cw, 1, 0));
        kern::KVb vb;
        vb.free = 1;
        vb.x[0] = 0.7, vb.x[1] = -0.3, vb.x[2] = 0.05;
        for (int k = 3; k < 9; k++) vb.x[k] = 0.01 * k;
        P.vbs.push_back(vb);

        kern::KWheel kw;
        kw.cam = 0, kw.vb = 0;
        put_mat(T_bi.R * T_bc.R, kw.Rbic);
        kw.vpred[0] = vx - wz * T_bi.t.y();
        kw.vpred[1] = wz * T_bi.t.x();
        kw.vpred[2] = 0.0;
        kw.w[0] = 1.0 / sv, kw.w[1] = kw.w[2] = 1.0 / snh;
        kw.huber = 0.0;
        P.wheels.push_back(kw);

        double r_d[3], J_d[3 * 15], r_f[3], J_f[3 * 15];
        kern::ba_eval_wheel<double>(P, 0, r_d, J_d);
        kern::ba_eval_wheel<float>(P, 0, r_f, J_f);

        ba::PoseBlock pb;
        pb.set(T_cw);
        ba::WheelVelCost cost(T_bi, T_bc.R, vx, wz, sv, snh);
        double r_c[3], Jp_c[3 * 7], Jv_c[3 * 9];
        const double *x[2] = {pb.x, vb.x};
        double *J[2] = {Jp_c, Jv_c};
        EXPECT(cost.Evaluate(x, r_c, J));

        double J_c[3 * 15];
        for (int i = 0; i < 3; i++) {
            for (int k = 0; k < 6; k++) J_c[15 * i + k] = Jp_c[7 * i + k];
            for (int k = 0; k < 9; k++) J_c[15 * i + 6 + k] = Jv_c[9 * i + k];
        }

        const double max_w_d = std::max(max_err_abs_rel(r_d, r_c, 3), max_err_abs_rel(J_d, J_c, 3 * 15));
        const double max_w_f = std::max(max_err_f32_f64(r_f, r_d, 3), max_err_f32_f64(J_f, J_d, 3 * 15));
        EXPECT(max_w_d < 1e-9);
        EXPECT(max_w_f < 1e-3);
        std::printf("1d hook_wheel: max_err_f64_vs_ceres=%.2e, max_rel_f32_vs_f64=%.2e\n", max_w_d, max_w_f);
    }

    // 1e. Wheel-gyro relative position: dead reckoning on an arc + factor Jacobian vs numeric
    {
        std::vector<ImuSample> im;
        std::vector<OdomSample> od;
        const double vx = 1.0, wz = 0.5;
        for (int k = 0; k <= 400; k++) {
            ImuSample s{};
            s.t = 0.005 * k, s.gyr[2] = wz, s.acc[2] = 9.81;
            im.push_back(s);
        }
        for (int k = 0; k <= 40; k++) od.push_back({0.05 * k, vx, wz});
        Mat3 dR;
        Vec3 dp;
        double dist = 0;
        EXPECT(wheel_gyro_delta(im, od, 0.0, 2.0, Vec3::Zero(), SE3(), 1.0, &dR, &dp, &dist));
        const Vec3 dp_true(std::sin(wz * 2.0) / wz, (1 - std::cos(wz * 2.0)) / wz, 0.0);
        const double e_dr = (dp - dp_true).norm() + (dR - so3_exp(Vec3(0, 0, wz * 2.0))).norm() + std::abs(dist - 2.0);
        EXPECT(e_dr < 1e-6);

        const SE3 T_bc(so3_exp(Vec3(-1.4, 0.1, -0.2)), Vec3(0.03, 0.02, -0.01));
        const SE3 T_cb = T_bc.inv();
        const SE3 Tcw_i(so3_exp(Vec3(0.2, -0.3, 0.5)), Vec3(1.2, -0.5, 0.3));
        const SE3 Tcw_j(so3_exp(Vec3(0.25, -0.1, 0.9)), Vec3(0.4, 0.6, -0.2));
        kern::KProblem P;
        put_mat(T_cb.R, P.R_cb);
        for (int k = 0; k < 3; k++) P.t_cb[k] = T_cb.t[k], P.G[k] = kG[k];
        P.cams.push_back(make_kcam(Tcw_i, 1, -1));
        P.cams.push_back(make_kcam(Tcw_j, 1, -1));
        kern::KWheelRel wr;
        wr.ci = 0, wr.cj = 1, wr.dp[0] = 0.3, wr.dp[1] = -0.2, wr.dp[2] = 0.05, wr.w = 20.0, wr.huber = 0.0;
        P.wrels.push_back(wr);
        double r0[3], J[36], r_f[3], J_f[36];
        kern::ba_eval_wrel<double>(P, 0, r0, J);
        kern::ba_eval_wrel<float>(P, 0, r_f, J_f);
        // residual vs direct body-frame formula
        const SE3 Twb_i = Tcw_i.inv() * T_cb, Twb_j = Tcw_j.inv() * T_cb;
        const Vec3 r_ref = 20.0 * (Twb_i.R.transpose() * (Twb_j.t - Twb_i.t) - Vec3(0.3, -0.2, 0.05));
        double e_r = 0;
        for (int k = 0; k < 3; k++) e_r = std::max(e_r, std::abs(r0[k] - r_ref[k]));
        // numeric Jacobian: R <- R Exp(dtheta), t <- t + dt, tangent (dt, dtheta)
        const double h = 1e-6;
        double e_j = 0;
        for (int c = 0; c < 2; c++)
            for (int d = 0; d < 6; d++) {
                kern::KProblem Q = P;
                SE3 T = c == 0 ? Tcw_i : Tcw_j;
                Vec3 e = Vec3::Zero();
                e[d % 3] = h;
                if (d < 3) T.t += e;
                else T.R = T.R * so3_exp(e);
                Q.cams[c] = make_kcam(T, 1, -1);
                double r1[3], Jx[36];
                kern::ba_eval_wrel<double>(Q, 0, r1, Jx);
                for (int i = 0; i < 3; i++) e_j = std::max(e_j, std::abs((r1[i] - r0[i]) / h - J[12 * i + 6 * c + d]));
            }
        const double max_wr_f = std::max(max_err_f32_f64(r_f, r0, 3), max_err_f32_f64(J_f, J, 36));
        EXPECT(e_r < 1e-9);
        EXPECT(e_j < 1e-4);
        EXPECT(max_wr_f < 1e-3);
        std::printf("1e hook_wrel: arc_err=%.2e res_err=%.2e jac_num_err=%.2e max_rel_f32_vs_f64=%.2e\n", e_dr, e_r, e_j, max_wr_f);
    }
}

// ----------------------------------------------------------------------------
// 2. pose_solve vs Ceres (no prior and with pose prior)
// ----------------------------------------------------------------------------
void test_pose_solve()
{
    const PinholeCamera cam = make_cam();
    const double huber = std::sqrt(5.991);
    std::mt19937 rng(202);
    std::uniform_real_distribution<double> Ux(-2.5, 2.5), Uy(-1.8, 1.8), Uz(3.0, 8.0);
    std::normal_distribution<double> N01(0.0, 1.0);
    std::uniform_real_distribution<double> Uout(20.0, 60.0), Uang(0.0, 2.0 * M_PI);

    const SE3 T_true(so3_exp(Vec3(0.15, -0.25, 0.1)), Vec3(0.4, -0.3, 0.2));
    std::vector<Vec3> Xs;
    std::vector<Vec2> us;
    while (Xs.size() < 150) {
        const Vec3 Xc(Ux(rng), Uy(rng), Uz(rng));
        Vec2 u = cam.project(Xc);
        if (u.x() < 20 || u.x() >= 732 || u.y() < 20 || u.y() >= 460) continue;
        const Vec3 Xw = T_true.inv() * Xc;
        if (Xs.size() % 10 == 0) {
            // 10% gross outliers (+20..60 px)
            const double mag = Uout(rng), ang = Uang(rng);
            u += Vec2(mag * std::cos(ang), mag * std::sin(ang));
        } else {
            u += Vec2(0.5 * N01(rng), 0.5 * N01(rng));
        }
        Xs.push_back(Xw);
        us.push_back(u);
    }

    const Vec3 dth = Vec3(1.0, -0.8, 0.6).normalized() * (3.0 * M_PI / 180.0);
    const Vec3 dt = Vec3(0.06, -0.05, 0.06);  // ~0.10 m
    const SE3 T_init(T_true.R * so3_exp(dth), T_true.t + dt);

    kern::KPoseProblem base_prob;
    base_prob.fx = cam.fx, base_prob.fy = cam.fy, base_prob.cx = cam.cx, base_prob.cy = cam.cy;
    base_prob.huber = huber;
    put_mat(T_init.R, base_prob.R);
    for (int k = 0; k < 3; k++) base_prob.t[k] = T_init.t[k];
    for (size_t i = 0; i < Xs.size(); i++) {
        kern::KPoseObs o;
        o.X[0] = Xs[i].x(), o.X[1] = Xs[i].y(), o.X[2] = Xs[i].z();
        o.u = us[i].x(), o.v = us[i].y(), o.inv_s = 1.0, o.active = 1;
        base_prob.obs.push_back(o);
    }

    auto run_case = [&](bool with_prior, const char *tag) {
        kern::KPoseProblem P_base = base_prob;
        SE3 T_prior;
        if (with_prior) {
            T_prior = SE3(T_true.R * so3_exp(Vec3(0.005, -0.004, 0.003)), T_true.t + Vec3(0.01, -0.01, 0.01));
            put_mat(T_prior.R, P_base.prior.R);
            const Vec3 cp = T_prior.center();
            for (int k = 0; k < 3; k++) P_base.prior.c[k] = cp[k];
            P_base.prior.wr = 1.0 / 0.01;
            P_base.prior.wp = 1.0 / 0.02;
        }

        // Ceres reference
        ba::PoseBlock pb;
        pb.set(T_init);
        ceres::Problem::Options po;
        po.manifold_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
        po.loss_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
        ba::PoseManifold pman;
        ceres::HuberLoss loss(huber);
        ceres::Problem cprob(po);
        cprob.AddParameterBlock(pb.x, 7, &pman);
        for (size_t i = 0; i < Xs.size(); i++) {
            cprob.AddResidualBlock(new ba::ReprojFixedPoint(ba::Proj(us[i], 1.0, cam), Xs[i]), &loss, pb.x);
        }
        if (with_prior) {
            cprob.AddResidualBlock(new ba::PosePriorCost(T_prior, 0.01, 0.02), nullptr, pb.x);
        }
        ceres::Solver::Summary sum;
        ceres::Solve(ceres_opts(false, 10), &cprob, &sum);
        const SE3 T_cer = pb.get();

        kern::KOptions ko;
        ko.max_iters = 10;

        kern::KPoseProblem Pd = P_base, Pf = P_base, Pc = P_base;
        const kern::KResult rd = kern::pose_solve<double>(Pd, ko);
        const kern::KResult rf = kern::pose_solve<float>(Pf, ko);
        kern::opcount_reset();
        const kern::KResult rc = kern::pose_solve<kern::cfloat>(Pc, ko);
        const unsigned long long ops = kern::g_ops[kern::PH_POSE_ONLY].total();

        const SE3 Td = pose_to_se3(Pd.R, Pd.t);
        const SE3 Tf = pose_to_se3(Pf.R, Pf.t);
        const SE3 Tc = pose_to_se3(Pc.R, Pc.t);

        const double rot_d_cer = rot_diff(Td.R, T_cer.R);
        const double trans_d_cer = (Td.t - T_cer.t).norm();
        const double cost_rel_d_cer = std::abs(rd.cost1 - sum.final_cost) / std::max(1.0, sum.final_cost);

        const double rot_f_d = rot_diff(Tf.R, Td.R);
        const double trans_f_d = (Tf.t - Td.t).norm();

        const double rot_c_f = rot_diff(Tc.R, Tf.R);
        const double trans_c_f = (Tc.t - Tf.t).norm();

        EXPECT(rd.usable && rf.usable && rc.usable);
        EXPECT(rot_d_cer < 1e-6);
        EXPECT(trans_d_cer < 1e-5);  // Ceres stops at function_tolerance=1e-6 (~1.3e-6 m from exact min)
        EXPECT(cost_rel_d_cer < 1e-6);
        EXPECT(rot_f_d < 1e-4);
        EXPECT(trans_f_d < 1e-4);
        EXPECT(rot_c_f < 1e-6);
        EXPECT(trans_c_f < 1e-6);
        EXPECT(ops > 0);

        std::printf("2 %s: f64_vs_ceres(rot=%.2e rad, t=%.2e m, cost=%.2e), f32_vs_f64(rot=%.2e, t=%.2e), "
                    "cfloat_vs_f32(%.2e/%.2e), ops=%llu, it=%d/%d\n",
                    tag, rot_d_cer, trans_d_cer, cost_rel_d_cer, rot_f_d, trans_f_d, rot_c_f, trans_c_f, ops,
                    rd.iterations, (int)sum.iterations.size() - 1);
    };

    run_case(false, "pose_solve");
    run_case(true, "pose_solve_prior");
}

// Helper: build the 6-camera arc + 300-point scene for tests 3 & 4
struct ArcScene {
    PinholeCamera cam;
    std::vector<SE3> T_true, T_init;
    std::vector<Vec3> X_true, X_init;
    struct Obs {
        int pt, cam;
        Vec2 u;
    };
    std::vector<Obs> obs;  // grouped by pt
};

ArcScene build_arc_scene()
{
    ArcScene sc;
    sc.cam = make_cam();
    std::mt19937 rng(303);
    std::uniform_real_distribution<double> Ux(-2.0, 2.0), Uy(-1.5, 1.5), Uz(3.0, 5.0);
    std::normal_distribution<double> N01(0.0, 1.0);

    // 6 cameras along a 1 m arc (x from -0.5 to +0.5, z curving gently, looking toward (0,0,4))
    const Vec3 look_at(0.0, 0.0, 4.0);
    for (int k = 0; k < 6; k++) {
        const double s = -0.5 + 0.2 * k;  // 1.0 m span
        const double theta = s / 2.5;
        const Vec3 c(2.5 * std::sin(theta), 0.04 * (k - 2.5), 2.5 * (1.0 - std::cos(theta)));
        const Vec3 z = (look_at - c).normalized();
        const Vec3 x = Vec3::UnitY().cross(z).normalized();
        const Vec3 y = z.cross(x);
        Mat3 R_wc;
        R_wc.col(0) = x;
        R_wc.col(1) = y;
        R_wc.col(2) = z;
        const SE3 Tcw = SE3(R_wc, c).inv();
        sc.T_true.push_back(Tcw);
        if (k < 2) {
            sc.T_init.push_back(Tcw);
        } else {
            const Vec3 dth = Vec3(N01(rng), N01(rng), N01(rng)).normalized() * (1.0 * M_PI / 180.0);
            const Vec3 dt = Vec3(N01(rng), N01(rng), N01(rng)).normalized() * 0.03;
            sc.T_init.push_back(SE3(Tcw.R * so3_exp(dth), Tcw.t + dt));
        }
    }

    for (int i = 0; i < 300; i++) {
        const Vec3 X(Ux(rng), Uy(rng), Uz(rng));
        std::vector<ArcScene::Obs> p_obs;
        for (int k = 0; k < 6; k++) {
            const Vec3 Xc = sc.T_true[k] * X;
            if (Xc.z() <= 0.5) continue;
            const Vec2 u = sc.cam.project(Xc);
            if (!sc.cam.in_bounds(u)) continue;
            p_obs.push_back({(int)sc.X_true.size(), k, u + Vec2(0.5 * N01(rng), 0.5 * N01(rng))});
        }
        if (p_obs.size() < 2) continue;
        sc.X_true.push_back(X);
        sc.X_init.push_back(X + Vec3(N01(rng), N01(rng), N01(rng)).normalized() * 0.05);
        for (const auto &o : p_obs) sc.obs.push_back(o);
    }
    return sc;
}

// ----------------------------------------------------------------------------
// 3. ba_solve xyz vs Ceres
// ----------------------------------------------------------------------------
void test_ba_xyz()
{
    const ArcScene sc = build_arc_scene();
    const double huber = std::sqrt(5.991);

    kern::KProblem P;
    P.fx = sc.cam.fx, P.fy = sc.cam.fy, P.cx = sc.cam.cx, P.cy = sc.cam.cy;
    P.huber = huber, P.point_dim = 3;
    for (int k = 0; k < 6; k++) P.cams.push_back(make_kcam(sc.T_init[k], k >= 2 ? 1 : 0));
    for (const Vec3 &X : sc.X_init) {
        kern::KPoint kp;
        kp.X[0] = X.x(), kp.X[1] = X.y(), kp.X[2] = X.z();
        P.pts.push_back(kp);
    }
    for (const auto &o : sc.obs) P.obs.push_back({o.pt, o.cam, o.u.x(), o.u.y(), 1.0, 1});

    // Ceres reference
    std::vector<ba::PoseBlock> pb(6);
    for (int k = 0; k < 6; k++) pb[k].set(sc.T_init[k]);
    std::vector<std::array<double, 3>> Xc(sc.X_init.size());
    for (size_t i = 0; i < sc.X_init.size(); i++) Xc[i] = {sc.X_init[i].x(), sc.X_init[i].y(), sc.X_init[i].z()};

    ceres::Problem::Options po;
    po.manifold_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
    po.loss_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
    ba::PoseManifold pman;
    ceres::HuberLoss loss(huber);
    ceres::Problem cprob(po);
    for (int k = 0; k < 6; k++) {
        cprob.AddParameterBlock(pb[k].x, 7, &pman);
        if (k < 2) cprob.SetParameterBlockConstant(pb[k].x);
    }
    for (const auto &o : sc.obs) {
        cprob.AddResidualBlock(new ba::ReprojXYZ(ba::Proj(o.u, 1.0, sc.cam)), &loss, pb[o.cam].x, Xc[o.pt].data());
    }
    ceres::Solver::Summary sum;
    ceres::Solve(ceres_opts(true, 10), &cprob, &sum);

    kern::KOptions ko;
    ko.max_iters = 10;
    kern::KProblem Pd = P, Pf = P;
    const kern::KResult rd = kern::ba_solve<double>(Pd, ko);
    const kern::KResult rf = kern::ba_solve<float>(Pf, ko);

    double max_c_d_cer = 0.0, max_c_f_d = 0.0;
    for (int k = 2; k < 6; k++) {
        const Vec3 c_cer = pb[k].get().center();
        const Vec3 c_d = kcam_to_se3(Pd.cams[k]).center();
        const Vec3 c_f = kcam_to_se3(Pf.cams[k]).center();
        max_c_d_cer = std::max(max_c_d_cer, (c_d - c_cer).norm());
        max_c_f_d = std::max(max_c_f_d, (c_f - c_d).norm());
    }
    const double cost_rel_d_cer = std::abs(rd.cost1 - sum.final_cost) / std::max(1.0, sum.final_cost);
    const double cost_rel_f_d = std::abs(rf.cost1 - rd.cost1) / std::max(1.0, rd.cost1);

    EXPECT(rd.usable && rf.usable);
    EXPECT(cost_rel_d_cer < 1e-5);
    EXPECT(max_c_d_cer < 1e-5);
    EXPECT(max_c_f_d < 1e-3);
    EXPECT(cost_rel_f_d < 1e-3);

    std::printf("3 ba_xyz: pts=%zu obs=%zu f64_vs_ceres(c=%.2e m, cost=%.2e), f32_vs_f64(c=%.2e m, cost=%.2e), "
                "it=%d/%d, arena=%zu B\n",
                P.pts.size(), P.obs.size(), max_c_d_cer, cost_rel_d_cer, max_c_f_d, cost_rel_f_d,
                rd.iterations, rf.iterations, rd.arena_bytes);
}

// ----------------------------------------------------------------------------
// 4. ba_solve invdepth vs Ceres
// ----------------------------------------------------------------------------
void test_ba_invdepth()
{
    const ArcScene sc = build_arc_scene();
    const double huber = std::sqrt(5.991);

    kern::KProblem P;
    P.fx = sc.cam.fx, P.fy = sc.cam.fy, P.cx = sc.cam.cx, P.cy = sc.cam.cy;
    P.huber = huber, P.point_dim = 1, P.rho_min = 1e-6;
    for (int k = 0; k < 6; k++) P.cams.push_back(make_kcam(sc.T_init[k], k >= 2 ? 1 : 0));

    // Group observations from sc.obs by original pt
    std::vector<std::vector<ArcScene::Obs>> by_pt(sc.X_init.size());
    for (const auto &o : sc.obs) by_pt[o.pt].push_back(o);

    for (size_t i = 0; i < sc.X_init.size(); i++) {
        // host = first free camera (cam >= 2) seeing the point
        int host_cam = -1;
        Vec2 host_u;
        for (const auto &o : by_pt[i]) {
            if (o.cam >= 2) {
                host_cam = o.cam;
                host_u = o.u;
                break;
            }
        }
        if (host_cam < 0) continue;
        const Vec3 Xh = sc.T_init[host_cam] * sc.X_init[i];
        if (Xh.z() <= 1e-3) continue;
        const Vec2 n = sc.cam.normalize(host_u);
        kern::KPoint kp;
        kp.b[0] = n.x(), kp.b[1] = n.y(), kp.b[2] = 1.0;
        kp.rho = 1.0 / Xh.z();
        kp.host = host_cam;

        const int pi = (int)P.pts.size();
        int n_res = 0;
        for (const auto &o : by_pt[i]) {
            if (o.cam == host_cam) continue;
            P.obs.push_back({pi, o.cam, o.u.x(), o.u.y(), 1.0, 1});
            n_res++;
        }
        if (n_res == 0) continue;
        P.pts.push_back(kp);
    }

    // Ceres reference
    std::vector<ba::PoseBlock> pb(6);
    for (int k = 0; k < 6; k++) pb[k].set(sc.T_init[k]);
    std::vector<double> rhos(P.pts.size());
    for (size_t i = 0; i < P.pts.size(); i++) rhos[i] = P.pts[i].rho;

    ceres::Problem::Options po;
    po.manifold_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
    po.loss_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
    ba::PoseManifold pman;
    ceres::HuberLoss loss(huber);
    ceres::Problem cprob(po);
    for (int k = 0; k < 6; k++) {
        cprob.AddParameterBlock(pb[k].x, 7, &pman);
        if (k < 2) cprob.SetParameterBlockConstant(pb[k].x);
    }
    for (size_t i = 0; i < P.pts.size(); i++) {
        cprob.AddParameterBlock(&rhos[i], 1);
        cprob.SetParameterLowerBound(&rhos[i], 0, 1e-6);
    }
    for (const auto &o : P.obs) {
        const auto &kp = P.pts[o.pt];
        const Vec3 b(kp.b[0], kp.b[1], kp.b[2]);
        cprob.AddResidualBlock(new ba::ReprojInvDepth(ba::Proj(Vec2(o.u, o.v), o.inv_s, sc.cam), b), &loss,
                               pb[kp.host].x, pb[o.cam].x, &rhos[o.pt]);
    }
    ceres::Solver::Summary sum;
    ceres::Solve(ceres_opts(true, 10), &cprob, &sum);

    kern::KOptions ko;
    ko.max_iters = 10;
    kern::KProblem Pd = P, Pf = P;
    const kern::KResult rd = kern::ba_solve<double>(Pd, ko);
    const kern::KResult rf = kern::ba_solve<float>(Pf, ko);

    double max_c_d_cer = 0.0, max_c_f_d = 0.0;
    for (int k = 2; k < 6; k++) {
        const Vec3 c_cer = pb[k].get().center();
        const Vec3 c_d = kcam_to_se3(Pd.cams[k]).center();
        const Vec3 c_f = kcam_to_se3(Pf.cams[k]).center();
        max_c_d_cer = std::max(max_c_d_cer, (c_d - c_cer).norm());
        max_c_f_d = std::max(max_c_f_d, (c_f - c_d).norm());
    }
    const double cost_rel_d_cer = std::abs(rd.cost1 - sum.final_cost) / std::max(1.0, sum.final_cost);
    const double cost_rel_f_d = std::abs(rf.cost1 - rd.cost1) / std::max(1.0, rd.cost1);

    EXPECT(rd.usable && rf.usable);
    EXPECT(cost_rel_d_cer < 1e-5);
    EXPECT(max_c_d_cer < 1e-5);
    EXPECT(max_c_f_d < 1e-3);
    EXPECT(cost_rel_f_d < 1e-3);

    std::printf("4 ba_invdepth: pts=%zu obs=%zu f64_vs_ceres(c=%.2e m, cost=%.2e), f32_vs_f64(c=%.2e m, cost=%.2e), "
                "it=%d/%d, arena=%zu B\n",
                P.pts.size(), P.obs.size(), max_c_d_cer, cost_rel_d_cer, max_c_f_d, cost_rel_f_d,
                rd.iterations, rf.iterations, rd.arena_bytes);
}

// ----------------------------------------------------------------------------
// 5. Visual + IMU BA
// ----------------------------------------------------------------------------
void test_ba_vi()
{
    const PinholeCamera cam = make_cam();
    const double huber = std::sqrt(5.991);
    const SE3 T_bc(so3_exp(Vec3(0.15, -0.1, 0.05)), Vec3(0.05, -0.02, 0.03));
    const SE3 T_cb = T_bc.inv();

    const std::vector<ImuSample> imu = gen_imu(-0.02, 2.05, 200.0, kTrajBa, kTrajBg);
    const double times[5] = {0.0, 0.5, 1.0, 1.5, 2.0};
    std::vector<SE3> T_cw_true(5), T_cw_init(5);
    std::vector<Vec3> v_true(5), v_init(5), ba_init(5), bg_init(5);

    std::mt19937 rng(505);
    std::normal_distribution<double> N01(0.0, 1.0);
    std::uniform_real_distribution<double> Ux(-1.8, 1.8), Uy(-1.2, 1.2), Uz(2.5, 7.0);

    for (int k = 0; k < 5; k++) {
        const double t = times[k];
        const SE3 Twb(traj_R(t), traj_p(t));
        T_cw_true[k] = (Twb * T_bc).inv();
        v_true[k] = traj_v(t);
        if (k == 0) {
            T_cw_init[k] = T_cw_true[k];
            v_init[k] = v_true[k];
            ba_init[k] = kTrajBa;
            bg_init[k] = kTrajBg;
        } else {
            const Vec3 dth = Vec3(N01(rng), N01(rng), N01(rng)).normalized() * (1.0 * M_PI / 180.0);
            const Vec3 dt = Vec3(N01(rng), N01(rng), N01(rng)).normalized() * 0.03;
            T_cw_init[k] = SE3(T_cw_true[k].R * so3_exp(dth), T_cw_true[k].t + dt);
            v_init[k] = v_true[k] + Vec3(0.05 * N01(rng), 0.05 * N01(rng), 0.05 * N01(rng));
            ba_init[k] = kTrajBa + Vec3(0.005 * N01(rng), 0.005 * N01(rng), 0.005 * N01(rng));
            bg_init[k] = kTrajBg + Vec3(0.001 * N01(rng), 0.001 * N01(rng), 0.001 * N01(rng));
        }
    }

    // 200 points visible in >= 2 keyframes
    std::vector<Vec3> X_true, X_init;
    struct ViObs {
        int pt, cam;
        Vec2 u;
    };
    std::vector<ViObs> obs;
    int tries = 0;
    while ((int)X_true.size() < 200 && tries < 5000) {
        tries++;
        const int ref = (int)X_true.size() % 5;
        const Vec3 Xc_ref(Ux(rng), Uy(rng), Uz(rng));
        const Vec3 Xw = T_cw_true[ref].inv() * Xc_ref;
        std::vector<ViObs> p_obs;
        for (int k = 0; k < 5; k++) {
            const Vec3 Xc = T_cw_true[k] * Xw;
            if (Xc.z() <= 0.5) continue;
            const Vec2 u = cam.project(Xc);
            if (!cam.in_bounds(u)) continue;
            p_obs.push_back({(int)X_true.size(), k, u + Vec2(0.5 * N01(rng), 0.5 * N01(rng))});
        }
        if (p_obs.size() < 2) continue;
        X_true.push_back(Xw);
        X_init.push_back(Xw + Vec3(N01(rng), N01(rng), N01(rng)).normalized() * 0.05);
        for (const auto &o : p_obs) obs.push_back(o);
    }
    EXPECT((int)X_true.size() == 200);

    // Preintegrate between consecutive keyframes
    std::vector<ImuPreint> pres(4);
    for (int k = 0; k < 4; k++) {
        EXPECT(preintegrate(imu, times[k], times[k + 1], ba_init[k], bg_init[k], imu_noise_default(), &pres[k]));
    }

    kern::KProblem P;
    P.fx = cam.fx, P.fy = cam.fy, P.cx = cam.cx, P.cy = cam.cy;
    P.huber = huber, P.point_dim = 3;
    put_mat(T_cb.R, P.R_cb);
    for (int c = 0; c < 3; c++) P.t_cb[c] = T_cb.t[c], P.G[c] = kG[c];

    for (int k = 0; k < 5; k++) {
        P.cams.push_back(make_kcam(T_cw_init[k], k > 0 ? 1 : 0, k));
        kern::KVb vb;
        vb.free = k > 0 ? 1 : 0;
        for (int c = 0; c < 3; c++) vb.x[c] = v_init[k][c], vb.x[3 + c] = ba_init[k][c], vb.x[6 + c] = bg_init[k][c];
        P.vbs.push_back(vb);
    }
    for (const Vec3 &X : X_init) {
        kern::KPoint kp;
        kp.X[0] = X.x(), kp.X[1] = X.y(), kp.X[2] = X.z();
        P.pts.push_back(kp);
    }
    for (const auto &o : obs) P.obs.push_back({o.pt, o.cam, o.u.x(), o.u.y(), 1.0, 1});
    for (int k = 0; k < 4; k++) P.imus.push_back(fill_kimu(k, k + 1, k, k + 1, pres[k]));

    // Ceres reference
    std::vector<ba::PoseBlock> pb(5);
    std::vector<std::array<double, 9>> vbc(5);
    std::vector<std::array<double, 3>> Xc(X_init.size());
    for (int k = 0; k < 5; k++) {
        pb[k].set(T_cw_init[k]);
        for (int c = 0; c < 3; c++) vbc[k][c] = v_init[k][c], vbc[k][3 + c] = ba_init[k][c], vbc[k][6 + c] = bg_init[k][c];
    }
    for (size_t i = 0; i < X_init.size(); i++) Xc[i] = {X_init[i].x(), X_init[i].y(), X_init[i].z()};

    ceres::Problem::Options po;
    po.manifold_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
    po.loss_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
    ba::PoseManifold pman;
    ceres::HuberLoss loss(huber);
    ceres::Problem cprob(po);
    for (int k = 0; k < 5; k++) {
        cprob.AddParameterBlock(pb[k].x, 7, &pman);
        cprob.AddParameterBlock(vbc[k].data(), 9);
        if (k == 0) {
            cprob.SetParameterBlockConstant(pb[k].x);
            cprob.SetParameterBlockConstant(vbc[k].data());
        }
    }
    for (const auto &o : obs) {
        cprob.AddResidualBlock(new ba::ReprojXYZ(ba::Proj(o.u, 1.0, cam)), &loss, pb[o.cam].x, Xc[o.pt].data());
    }
    for (int k = 0; k < 4; k++) {
        cprob.AddResidualBlock(new ba::ImuCost(pres[k], T_bc, kG), nullptr, pb[k].x, vbc[k].data(), pb[k + 1].x, vbc[k + 1].data());
    }
    ceres::Solver::Summary sum;
    ceres::Solve(ceres_opts(true, 10), &cprob, &sum);

    kern::KOptions ko;
    ko.max_iters = 10;
    kern::KProblem Pd = P, Pf = P;
    const kern::KResult rd = kern::ba_solve<double>(Pd, ko);
    const kern::KResult rf = kern::ba_solve<float>(Pf, ko);

    double max_c_d_cer = 0.0, max_c_f_d = 0.0;
    for (int k = 1; k < 5; k++) {
        const Vec3 c_cer = pb[k].get().center();
        const Vec3 c_d = kcam_to_se3(Pd.cams[k]).center();
        const Vec3 c_f = kcam_to_se3(Pf.cams[k]).center();
        max_c_d_cer = std::max(max_c_d_cer, (c_d - c_cer).norm());
        max_c_f_d = std::max(max_c_f_d, (c_f - c_d).norm());
    }
    const double cost_rel_d_cer = std::abs(rd.cost1 - sum.final_cost) / std::max(1.0, sum.final_cost);
    const double cost_rel_f_d = std::abs(rf.cost1 - rd.cost1) / std::max(1.0, rd.cost1);

    EXPECT(rd.usable);
    EXPECT(cost_rel_d_cer < 1e-4);
    EXPECT(max_c_d_cer < 1e-4);
    EXPECT(rf.usable);
    EXPECT(max_c_f_d < 5e-3);

    std::printf("5 ba_vi: pts=%zu obs=%zu imus=%zu f64_vs_ceres(c=%.2e m, cost=%.2e), f32_vs_f64(c=%.2e m, cost=%.2e), "
                "it=%d/%d, arena=%zu B\n",
                P.pts.size(), P.obs.size(), P.imus.size(), max_c_d_cer, cost_rel_d_cer, max_c_f_d, cost_rel_f_d,
                rd.iterations, rf.iterations, rd.arena_bytes);
}

// ----------------------------------------------------------------------------
// 6. Arena allocator
// ----------------------------------------------------------------------------
void test_arena()
{
    unsigned char buf[1024];
    kern::Arena a;
    a.init(buf, sizeof(buf));
    EXPECT(a.used == 0 && a.peak == 0 && a.capacity == 1024);

    void *p1 = a.alloc(1, 64);
    EXPECT(p1 != nullptr);
    EXPECT((reinterpret_cast<uintptr_t>(p1) % 64) == 0);
    const size_t u1 = a.used;
    EXPECT(u1 > 0 && a.peak == u1);

    const size_t m1 = a.mark();
    EXPECT(m1 == u1);

    void *p2 = a.alloc(200, 64);
    EXPECT(p2 != nullptr);
    EXPECT((reinterpret_cast<uintptr_t>(p2) % 64) == 0);
    EXPECT(reinterpret_cast<uintptr_t>(p2) >= reinterpret_cast<uintptr_t>(p1) + 64);
    const size_t peak_after_p2 = a.peak;
    EXPECT(peak_after_p2 == a.used && peak_after_p2 >= u1 + 200);

    // Exhaustion returns nullptr and does not alter used or peak
    const size_t rem = a.capacity - a.used;
    void *p_fail = a.alloc(rem + 1, 64);
    EXPECT(p_fail == nullptr);
    EXPECT(a.used == peak_after_p2);
    EXPECT(a.peak == peak_after_p2);

    // Release restores used while preserving peak
    a.release(m1);
    EXPECT(a.used == m1);
    EXPECT(a.peak == peak_after_p2);

    // Smaller alloc after release stays below peak
    void *p3 = a.alloc(64, 64);
    EXPECT(p3 != nullptr);
    EXPECT((reinterpret_cast<uintptr_t>(p3) % 64) == 0);
    EXPECT(a.peak == peak_after_p2);

    std::printf("6 arena: cap=%zu u1=%zu peak=%zu used_after_rel=%zu\n", a.capacity, u1, a.peak, a.used);
}

// ----------------------------------------------------------------------------
// 7. klt_kernel (subpixel translation, photometric invariance, FB rejection)
// ----------------------------------------------------------------------------
void test_klt()
{
    constexpr int W = 320, H = 240;
    constexpr float dx_true = 3.35f, dy_true = -2.65f;

    auto eval_tex = [](float x, float y) -> float {
        float v = 80.0f + 20.0f * std::sin(0.11f * x + 0.04f * y) + 18.0f * std::cos(0.03f * x - 0.12f * y) +
                  11.0f * std::sin(0.29f * x - 0.17f * y) + 9.0f * std::cos(0.19f * x + 0.31f * y);
        for (int gy = 0; gy < 4; gy++) {
            for (int gx = 0; gx < 4; gx++) {
                const float cx = 65.0f + (float)gx * 60.0f;
                const float cy = 55.0f + (float)gy * 42.0f;
                const float dx = x - cx, dy = y - cy;
                const float amp = ((gx + gy) & 1) ? 10.0f : -10.0f;
                v += amp * std::exp(-(dx * dx + dy * dy) / (2.0f * 9.0f * 9.0f));
            }
        }
        return v;
    };
    auto clamp_u8 = [](float v) -> uint8_t {
        const int iv = (int)std::lround(v);
        return (uint8_t)std::max(0, std::min(255, iv));
    };

    std::vector<uint8_t> img0((size_t)W * H), img1((size_t)W * H);
    for (int y = 0; y < H; y++) {
        for (int x = 0; x < W; x++) {
            img0[(size_t)y * W + x] = clamp_u8(eval_tex((float)x, (float)y));
            img1[(size_t)y * W + x] = clamp_u8(eval_tex((float)x - dx_true, (float)y - dy_true));
        }
    }

    std::vector<kern::KltPt> pts0;
    pts0.reserve(16);
    for (int gy = 0; gy < 4; gy++) {
        for (int gx = 0; gx < 4; gx++) {
            pts0.push_back({75.0f + (float)gx * 55.0f, 65.0f + (float)gy * 36.0f});
        }
    }

    auto eval_track = [&](const kern::KltPyr &p0, const kern::KltPyr &p1, const kern::KltOptions &opt, int *out_ok,
                          double *out_max_err, double *out_med_err) {
        std::vector<kern::KltPt> pts1(pts0.size());
        std::vector<uint8_t> st(pts0.size(), 0);
        kern::klt_track_fb(p0, p1, pts0.data(), pts1.data(), st.data(), (int)pts0.size(), false, opt, 0.5f);
        std::vector<double> errs;
        errs.reserve(pts0.size());
        double max_e = 0.0;
        for (size_t i = 0; i < pts0.size(); i++) {
            if (st[i] != 1) continue;
            const double ex = (double)pts1[i].x - ((double)pts0[i].x + (double)dx_true);
            const double ey = (double)pts1[i].y - ((double)pts0[i].y + (double)dy_true);
            const double e = std::hypot(ex, ey);
            errs.push_back(e);
            max_e = std::max(max_e, e);
        }
        *out_ok = (int)errs.size();
        *out_max_err = max_e;
        if (errs.empty()) {
            *out_med_err = 1e9;
        } else {
            std::sort(errs.begin(), errs.end());
            const size_t m = errs.size() / 2;
            *out_med_err = (errs.size() % 2 == 1) ? errs[m] : 0.5 * (errs[m - 1] + errs[m]);
        }
    };

    kern::opcount_reset();
    kern::KltPyr pyr0, pyr1;
    kern::klt_build_pyr(img0.data(), W, H, W, 3, &pyr0, true);
    kern::klt_build_pyr(img1.data(), W, H, W, 3, &pyr1, true);

    kern::KltOptions opt;
    opt.win = 11;
    opt.max_level = 3;
    opt.max_iters = 30;
    opt.count_ops = true;

    int ok_none = 0, ok_mn = 0, ok_aff = 0;
    double max_none = 0.0, max_mn = 0.0, max_aff = 0.0, med_tmp = 0.0;

    opt.photo = kern::KltPhoto::None;
    eval_track(pyr0, pyr1, opt, &ok_none, &max_none, &med_tmp);
    opt.photo = kern::KltPhoto::MeanNorm;
    eval_track(pyr0, pyr1, opt, &ok_mn, &max_mn, &med_tmp);
    opt.photo = kern::KltPhoto::Affine;
    eval_track(pyr0, pyr1, opt, &ok_aff, &max_aff, &med_tmp);

    const unsigned long long pyr_ops = kern::g_ops[kern::PH_KLT_PYR].total();
    const unsigned long long track_ops = kern::g_ops[kern::PH_KLT_TRACK].total();

    EXPECT(ok_none == 16 && max_none < 0.15);
    EXPECT(ok_mn == 16 && max_mn < 0.15);
    EXPECT(ok_aff == 16 && max_aff < 0.15);
    EXPECT(pyr_ops > 0 && track_ops > 0);

    // 3. Multiplicative exposure jump: img1_exp = clamp(1.7 * img1)
    std::vector<uint8_t> img1_exp((size_t)W * H);
    for (size_t i = 0; i < img1.size(); i++) img1_exp[i] = clamp_u8(1.7f * (float)img1[i]);
    kern::KltPyr pyr1_exp;
    kern::klt_build_pyr(img1_exp.data(), W, H, W, 3, &pyr1_exp, false);

    opt.count_ops = false;
    int ok_exp_mn = 0, ok_exp_aff = 0;
    double med_exp_mn = 0.0, med_exp_aff = 0.0, max_tmp = 0.0;

    opt.photo = kern::KltPhoto::MeanNorm;
    eval_track(pyr0, pyr1_exp, opt, &ok_exp_mn, &max_tmp, &med_exp_mn);
    opt.photo = kern::KltPhoto::Affine;
    eval_track(pyr0, pyr1_exp, opt, &ok_exp_aff, &max_tmp, &med_exp_aff);

    EXPECT(ok_exp_mn >= 14 && med_exp_mn < 0.15);
    EXPECT(ok_exp_aff >= 14 && med_exp_aff < 0.15);

    // 4. Affine contrast + brightness offset: img1_aff = clamp(1.3 * img1 + 30)
    std::vector<uint8_t> img1_aff((size_t)W * H);
    for (size_t i = 0; i < img1.size(); i++) img1_aff[i] = clamp_u8(1.3f * (float)img1[i] + 30.0f);
    kern::KltPyr pyr1_aff;
    kern::klt_build_pyr(img1_aff.data(), W, H, W, 3, &pyr1_aff, false);

    int ok_aff2 = 0;
    double med_aff2 = 0.0;
    opt.photo = kern::KltPhoto::Affine;
    eval_track(pyr0, pyr1_aff, opt, &ok_aff2, &max_tmp, &med_aff2);
    EXPECT(ok_aff2 >= 14 && med_aff2 < 0.2);

    // 5. FB outlier rejection: corrupt a 25x25 patch around 1 target point in img1
    std::vector<uint8_t> img1_corrupt = img1;
    const int target = 5;
    const int tx = (int)std::lround(pts0[target].x + dx_true);
    const int ty = (int)std::lround(pts0[target].y + dy_true);
    for (int py = ty - 12; py <= ty + 12; py++) {
        for (int px = tx - 12; px <= tx + 12; px++) {
            if (px >= 0 && px < W && py >= 0 && py < H) img1_corrupt[(size_t)py * W + px] = 0;
        }
    }
    kern::KltPyr pyr1_corrupt;
    kern::klt_build_pyr(img1_corrupt.data(), W, H, W, 3, &pyr1_corrupt, false);

    std::vector<kern::KltPt> pts1_fb(pts0.size());
    std::vector<uint8_t> st_fb(pts0.size(), 0);
    opt.photo = kern::KltPhoto::None;
    kern::klt_track_fb(pyr0, pyr1_corrupt, pts0.data(), pts1_fb.data(), st_fb.data(), (int)pts0.size(), false, opt, 0.5f);
    EXPECT(st_fb[target] == 0);

    std::printf("7 klt_kernel: max_err(none=%.3f, mn=%.3f, aff=%.3f), exp_mn=%d/16(med=%.3f), "
                "exp_aff=%d/16(med=%.3f), aff=%d/16(med=%.3f), fb_rej=%d, ops=%llu/%llu\n",
                max_none, max_mn, max_aff, ok_exp_mn, med_exp_mn, ok_exp_aff, med_exp_aff, ok_aff2, med_aff2,
                (int)(st_fb[target] == 0), pyr_ops, track_ops);
}

// ----------------------------------------------------------------------------
// 8. feat_kernel (GFTT + upright BRIEF, tracks, pyramid octaves, photometric)
// ----------------------------------------------------------------------------
void test_feat()
{
    constexpr int W = 320, H = 240;

    struct RotRect {
        float cx, cy, hx, hy, ang, amp;
    };
    const RotRect rects[] = {
        {70.0f, 65.0f, 38.0f, 24.0f, 0.35f, 22.0f},
        {115.0f, 95.0f, 32.0f, 40.0f, -0.52f, -21.0f},
        {175.0f, 75.0f, 42.0f, 26.0f, 0.78f, 20.0f},
        {245.0f, 90.0f, 36.0f, 30.0f, -0.28f, -21.0f},
        {155.0f, 165.0f, 48.0f, 28.0f, 0.44f, 22.0f},
        {230.0f, 170.0f, 34.0f, 36.0f, -0.65f, -20.0f},
    };
    struct CheckerBlock {
        int x0, y0, x1, y1, cell;
        float amp;
    };
    const CheckerBlock blocks[] = {
        {24, 24, 118, 108, 7, 20.0f},
        {194, 24, 296, 108, 11, 20.0f},
        {24, 128, 128, 216, 10, 20.0f},
        {184, 128, 296, 216, 8, 20.0f},
    };

    std::vector<uint8_t> img((size_t)W * H);
    for (int y = 0; y < H; y++) {
        for (int x = 0; x < W; x++) {
            const float fx = (float)x, fy = (float)y;
            float v = 90.0f + 14.0f * std::sin(0.073f * fx + 0.041f * fy) +
                      12.0f * std::cos(0.037f * fx - 0.113f * fy) +
                      8.0f * std::sin(0.19f * fx - 0.083f * fy) +
                      6.0f * std::cos(0.13f * fx + 0.21f * fy);
            for (const auto &r : rects) {
                const float dx = fx - r.cx, dy = fy - r.cy;
                const float c = std::cos(r.ang), s = std::sin(r.ang);
                const float rx = c * dx + s * dy;
                const float ry = -s * dx + c * dy;
                if (std::abs(rx) <= r.hx && std::abs(ry) <= r.hy) v += r.amp;
            }
            for (const auto &b : blocks) {
                if (x >= b.x0 && x < b.x1 && y >= b.y0 && y < b.y1) {
                    const int parity = ((x - b.x0) / b.cell + (y - b.y0) / b.cell) & 1;
                    v += parity ? b.amp : -b.amp;
                }
            }
            const int iv = (int)std::lround(v);
            img[(size_t)y * W + x] = (uint8_t)std::max(20, std::min(160, iv));
        }
    }

    kern::opcount_reset();
    kern::FeatOptions opt;
    opt.levels = 3;
    opt.level_step = 2;
    opt.n = 200;
    opt.min_dist = 8.0f;
    opt.quality = 0.005f;
    opt.count_ops = true;

    const std::vector<kern::FeatTrack> tracks = {{80.0f, 70.0f}, {160.0f, 120.0f}, {240.0f, 170.0f}};
    std::vector<kern::FeatKp> out;
    kern::feat_extract_gftt_brief(img.data(), W, H, W, opt, tracks.data(), (int)tracks.size(), &out);

    EXPECT(out.size() >= 80);

    bool track_ok[3] = {false, false, false};
    int oct0 = 0, oct2 = 0, oct4 = 0, oct_other = 0;
    for (const auto &kp : out) {
        if (kp.track_id >= 0 && kp.track_id < 3) {
            if (kp.octave == 0 && std::abs(kp.x - tracks[kp.track_id].x) < 1e-4f &&
                std::abs(kp.y - tracks[kp.track_id].y) < 1e-4f) {
                track_ok[kp.track_id] = true;
            }
        }
        if (kp.octave == 0) oct0++;
        else if (kp.octave == 2) oct2++;
        else if (kp.octave == 4) oct4++;
        else oct_other++;
    }
    EXPECT(track_ok[0] && track_ok[1] && track_ok[2]);
    EXPECT(oct0 > 0 && oct2 > 0 && oct4 > 0 && oct_other == 0);

    bool spacing_ok = true;
    for (size_t i = 0; i < out.size(); i++) {
        for (size_t j = i + 1; j < out.size(); j++) {
            if (out[i].octave != out[j].octave) continue;
            const float sc = std::pow(opt.scale, (float)out[i].octave);
            const float d_lvl = std::hypot(out[i].x - out[j].x, out[i].y - out[j].y) / sc;
            if (d_lvl < opt.min_dist - 1e-3f) spacing_ok = false;
        }
    }
    EXPECT(spacing_ok);

    const unsigned long long det_ops = kern::g_ops[kern::PH_FEAT_DETECT].total();
    const unsigned long long desc_ops = kern::g_ops[kern::PH_FEAT_DESC].total();
    EXPECT(det_ops > 0 && desc_ops > 0);

    // Photometric & repeatability test of upright BRIEF
    std::vector<uint8_t> img_bright((size_t)W * H);
    for (size_t i = 0; i < img.size(); i++) {
        const int iv = (int)std::lround(1.5f * (float)img[i] + 10.0f);
        img_bright[i] = (uint8_t)std::max(0, std::min(255, iv));
    }

    std::vector<const kern::FeatKp *> ref_kps;
    std::vector<kern::FeatTrack> ref_tracks;
    for (const auto &kp : out) {
        if (kp.octave == 0) {
            ref_kps.push_back(&kp);
            ref_tracks.push_back({kp.x, kp.y});
        }
    }

    kern::FeatOptions opt_desc = opt;
    opt_desc.levels = 1;
    opt_desc.n = (int)ref_tracks.size();
    opt_desc.count_ops = false;
    std::vector<kern::FeatKp> out_bright;
    kern::feat_extract_gftt_brief(img_bright.data(), W, H, W, opt_desc, ref_tracks.data(), (int)ref_tracks.size(),
                                  &out_bright);
    EXPECT(out_bright.size() == ref_kps.size());

    auto hamming = [](const uint8_t a[32], const uint8_t b[32]) -> int {
        int d = 0;
        for (int k = 0; k < 32; k++) d += __builtin_popcount((unsigned)(a[k] ^ b[k]));
        return d;
    };

    std::vector<int> mono_dists;
    mono_dists.reserve(out_bright.size());
    for (size_t i = 0; i < out_bright.size() && i < ref_kps.size(); i++) {
        mono_dists.push_back(hamming(ref_kps[i]->desc, out_bright[i].desc));
    }
    std::sort(mono_dists.begin(), mono_dists.end());
    const int mono_ham_med = mono_dists.empty() ? 256 : mono_dists[mono_dists.size() / 2];
    EXPECT(mono_ham_med <= 4);

    std::mt19937 rng(808);
    double rand_ham_sum = 0.0;
    int rand_cnt = 0;
    if (out_bright.size() >= 2 && ref_kps.size() >= out_bright.size()) {
        std::uniform_int_distribution<size_t> Uidx(0, out_bright.size() - 1);
        for (int r = 0; r < 500; r++) {
            const size_t i = Uidx(rng);
            size_t j = Uidx(rng);
            if (j == i) j = (i + 1) % out_bright.size();
            rand_ham_sum += (double)hamming(ref_kps[i]->desc, out_bright[j].desc);
            rand_cnt++;
        }
    }
    const double rand_ham_avg = rand_cnt > 0 ? rand_ham_sum / (double)rand_cnt : 0.0;
    EXPECT(rand_ham_avg >= 90.0);

    std::printf("8 feat_kernel: n=%zu octs=(%d/%d/%d) mono_ham_med=%d rand_ham_avg=%.1f ops=%llu/%llu\n",
                out.size(), oct0, oct2, oct4, mono_ham_med, rand_ham_avg, det_ops, desc_ops);

    // 8b. Verify own FAST-9 + Shi-Tomasi (fast_th > 0) and 2x downsampled detection (det_ds = 2)
    {
        kern::FeatOptions opt_fast = opt;
        opt_fast.fast_th = 15;
        kern::opcount_reset();
        std::vector<kern::FeatKp> out_fast;
        kern::feat_extract_gftt_brief(img.data(), W, H, W, opt_fast, tracks.data(), (int)tracks.size(), &out_fast);
        const unsigned long long fast_ops = kern::g_ops[kern::PH_FEAT_DETECT].other;
        EXPECT(out_fast.size() >= 60);
        EXPECT(fast_ops > 0 && fast_ops < det_ops);

        kern::FeatOptions opt_ds = opt;
        opt_ds.det_ds = 2;
        kern::opcount_reset();
        std::vector<kern::FeatKp> out_ds;
        kern::feat_extract_gftt_brief(img.data(), W, H, W, opt_ds, tracks.data(), (int)tracks.size(), &out_ds);
        const unsigned long long ds_ops = kern::g_ops[kern::PH_FEAT_DETECT].other;
        EXPECT(out_ds.size() >= 60);
        EXPECT(ds_ops > 0 && ds_ops < det_ops);
        std::printf("8b feat_kernel fast/ds: n_fast=%zu (ops=%llu) n_ds=%zu (ops=%llu) vs base=%llu\n",
                    out_fast.size(), fast_ops, out_ds.size(), ds_ops, det_ops);
    }
}

// ----------------------------------------------------------------------------
// Rotate a textured angular patch from the optical axis to the T265 rim. The renderer
// uses full KB4 unprojection and a 3D rotation independently of the descriptor warp.
void test_kb4_spherical_brief()
{
    Camera c;
    c.model = CamModel::KB4;
    c.width = 848;
    c.height = 800;
    c.fx = 284.980896;
    c.fy = 286.102386;
    c.cx = 425.244385;
    c.cy = 398.46759;
    const double distortion[] = {-0.0073047108, 0.0434999317, -0.0412830412, 0.00765246013};
    std::copy_n(distortion, 4, c.d);
    c.T_bc[0] = c.T_bc[5] = c.T_bc[10] = c.T_bc[15] = 1.0;
    PinholeCamera cam;
    cam.init(c, "own");
    GfttParams p;
    p.kernel = "own";
    p.n = 1;
    p.blur_size = 3;

    auto observe = [&](double degrees, double azimuth, double phase, double frequency = 1.0) {
        const Vec3 axis(-std::sin(azimuth), std::cos(azimuth), 0);
        const Mat3 R = so3_exp(axis * (degrees * M_PI / 180.0));
        const Vec2 pos = cam.project_distorted(R.col(2));
        // Deliberately use a non-contiguous image to exercise stride-aware sampling.
        cv::Mat padded(c.height, c.width + 13, CV_8U, cv::Scalar(128));
        cv::Mat img = padded.colRange(0, c.width);
        std::vector<cv::KeyPoint> pixels;
        for (int y = std::max(0, (int)pos.y() - 43); y < std::min(c.height, (int)pos.y() + 44); y++)
            for (int x = std::max(0, (int)pos.x() - 43); x < std::min(c.width, (int)pos.x() + 44); x++)
                pixels.emplace_back((float)x, (float)y, 1.0f);
        const auto rect = cam.undistort(pixels);
        for (size_t i = 0; i < pixels.size(); i++) {
            const Vec2 n = cam.normalize(rect[i]);
            const Vec3 ray = R.transpose() * Vec3(n.x(), n.y(), 1.0);
            if (ray.z() <= 0) continue;
            const double x = frequency * c.fx * ray.x() / ray.z();
            const double y = frequency * c.fy * ray.y() / ray.z();
            img.at<uint8_t>((int)pixels[i].pt.y, (int)pixels[i].pt.x) =
                (uint8_t)std::lround(128 + 45 * std::sin(0.44 * x + 0.19 * y + phase)
                                        + 40 * std::cos(0.26 * y - 0.35 * x + phase)
                                        + 25 * std::sin(0.21 * x - 0.58 * y + 2 * phase));
        }
        return std::make_pair(img, cv::Point2f((float)pos.x(), (float)pos.y()));
    };

    auto distances_for = [&](const std::array<double, 3> &angles, double frequency, bool round_centers = false) {
        auto track_position = [round_centers](cv::Point2f pt) {
            if (round_centers) return cv::Point2f(std::round(pt.x), std::round(pt.y));
            return pt;
        };
        std::array<std::vector<int>, 3> distances;
        for (double angle : angles) {
            for (double azimuth : {0.25, 0.6, 2.55, 3.65}) {
                const double phase = angle + azimuth;
                const auto center = observe(0.0, azimuth, phase, frequency);
                const auto rim = observe(angle, azimuth, phase, frequency);
                const cv::Point2f a_pt = track_position(center.second), b_pt = track_position(rim.second);
                for (int mode = 0; mode < 3; mode++) {
                    p.kb4_patch = mode == 1;
                    p.kb4_spherical_patch = mode == 2;
                    std::vector<int> ia, ib;
                    const auto a = extract_gftt(center.first, cam, p, {a_pt}, &ia);
                    const auto b = extract_gftt(rim.first, cam, p, {b_pt}, &ib);
                    EXPECT(a->size() == 1 && b->size() == 1 && ia[0] == 0 && ib[0] == 0);
                    if (a->size() != 1 || b->size() != 1) continue;
                    distances[mode].push_back(hamming(a->d(0), b->d(0)));
                    EXPECT(b->kps[0].octave == 0 && b->kps[0].pt == b_pt && b->single_level);
                }
            }
        }
        const char *modes[] = {"raw", "pinhole", "spherical"};
        for (int mode = 0; mode < 3; mode++) {
            auto &d = distances[mode];
            EXPECT(d.size() == 12);
            if (d.empty()) continue;
            std::sort(d.begin(), d.end());
            const double median = (d[(d.size() - 1) / 2] + d[d.size() / 2]) * 0.5;
            std::printf("8 KB4 %.0f-%.0f deg frequency %.2f %s centers %s: Hamming min/median/max=%d/%.1f/%d, <=50 %zu/%zu, <=100 %zu/%zu\n",
                        angles.front(), angles.back(), frequency, round_centers ? "rounded" : "subpixel",
                        modes[mode], d.front(), median, d.back(),
                        (size_t)(std::upper_bound(d.begin(), d.end(), 50) - d.begin()), d.size(),
                        (size_t)(std::upper_bound(d.begin(), d.end(), 100) - d.begin()), d.size());
        }
        return distances;
    };
    const auto severe = distances_for({75.0, 80.0, 85.0}, 1.0);
    EXPECT(severe[2].size() == 12 && severe[2].back() <= 50);
    if (severe[0].size() == 12 && severe[1].size() == 12 && severe[2].size() == 12)
        EXPECT(severe[2][6] < severe[0][6] && severe[2][6] < severe[1][6]);
    const auto rounded = distances_for({75.0, 80.0, 85.0}, 1.0, true);
    EXPECT(rounded[2].size() == 12 && rounded[2][6] <= 50);
    const auto smooth = distances_for({75.0, 80.0, 85.0}, 0.25);
    const auto moderate = distances_for({15.0, 25.0, 35.0}, 1.0);
    EXPECT(smooth[0].size() == 12 && smooth[0][6] <= 50);
    EXPECT(moderate[0].size() == 12 && moderate[0][6] <= 50);
    EXPECT(moderate[1].size() == 12 && moderate[1][6] <= 50);

    // Skipping the pre-blur must still honor the input row stride.
    p.blur_size = 0;
    const auto padded = observe(80.0, 0.6, 1.0);
    const cv::Mat contiguous = padded.first.clone();
    for (int mode = 0; mode < 3; mode++) {
        p.kb4_patch = mode == 1;
        p.kb4_spherical_patch = mode == 2;
        std::vector<int> ia, ib;
        const auto a = extract_gftt(padded.first, cam, p, {padded.second}, &ia);
        const auto b = extract_gftt(contiguous, cam, p, {padded.second}, &ib);
        EXPECT(a->size() == 1 && b->size() == 1 && ia[0] == 0 && ib[0] == 0);
        if (a->size() == 1 && b->size() == 1) EXPECT(hamming(a->d(0), b->d(0)) == 0);
    }

    // Exercise cross-level sampling and dropped-track index alignment.
    p.n = 40;
    p.levels = 3;
    p.level_step = 2;
    p.brief_angle = 0.43f;
    const auto rim = observe(80.0, 0.6, 1.0);
    std::vector<int> indices;
    const auto f = extract_gftt(rim.first, cam, p, {{0, 0}, rim.second}, &indices);
    EXPECT(indices.size() == 2 && indices[0] == -1 && indices[1] == 0);
    EXPECT(!f->single_level && f->desc.rows == (int)f->size());
    EXPECT(std::any_of(f->kps.begin(), f->kps.end(), [](const auto &k) { return k.octave == 4; }));

    // The pinhole coordinates of the 80 degree track lie outside the clipped grid.
    cam.raw_search = true;
    EXPECT(f->raw_grid && f->size() > 0);
    if (f->size() == 0) return;
    EXPECT(!cam.in_bounds(f->kpu[0]));
    EXPECT(f->kps[0].octave == 0);
    const Vec2 n = cam.normalize(f->kpu[0]);
    const auto q = cam.search_projection(Vec3(n.x(), n.y(), 1.0));
    EXPECT(cam.search_visible(q.center));
    std::vector<int> hits;
    f->in_projection(q, 0.01, &hits, 0, 0);
    EXPECT(hits.size() == 1 && hits[0] == 0);
    f->in_projection(q, 0.01, &hits, 2, 2);
    EXPECT(hits.empty());

    // A point seen at octave zero near the axis must remain searchable at the rim.
    Pyramid pyr;
    pyr.init(1.2, 8);
    Matcher matcher(cam, pyr, MatchParams{});
    MapPoint point;
    point.X = Vec3(n.x(), n.y(), 1);
    point.normal = point.X.normalized();
    point.max_dist = point.X.norm();
    point.track_frame = 1;
    MapPoint::Desc descriptor;
    descriptor.n = point.normal;
    std::memcpy(descriptor.d, f->d(0), 32);
    point.descs.push_back(descriptor);
    Frame current;
    current.id = 1;
    current.f = f;
    current.reset_matches();
    EXPECT(matcher.search_local(current, {&point}, 1.0) == 1 && current.mps[0] == &point);

    // Bidirectional regression: a point observed at the rim (oct=0) must remain searchable
    // at the optical axis (oct=0) at equal distance via both search_local and search_by_projection.
    const auto axis = observe(0.0, 0.6, 1.0);
    std::vector<int> c_indices;
    const auto fc = extract_gftt(axis.first, cam, p, {axis.second}, &c_indices);
    EXPECT(fc->raw_grid && fc->size() > 0 && c_indices.size() == 1 && c_indices[0] == 0);
    if (fc->size() > 0) {
        EXPECT(fc->kps[0].octave == 0);
        const Vec2 nc = cam.normalize(fc->kpu[0]);
        MapPoint rim_pt;
        rim_pt.X = Vec3(nc.x(), nc.y(), 1.0).normalized();
        rim_pt.normal = rim_pt.X;
        rim_pt.max_dist = rim_pt.X.norm() * pyr.s[f->kps[0].octave];
        rim_pt.min_dist = rim_pt.max_dist / pyr.s.back();
        rim_pt.track_frame = 2;
        MapPoint::Desc rim_desc;
        rim_desc.n = rim_pt.normal;
        rim_desc.octave = f->kps[0].octave;
        std::memcpy(rim_desc.d, f->d(0), 32);
        rim_pt.descs.push_back(rim_desc);
        Frame center_frame;
        center_frame.id = 2;
        center_frame.f = fc;
        center_frame.reset_matches();
        EXPECT(matcher.search_local(center_frame, {&rim_pt}, 1.0) == 1 && center_frame.mps[0] == &rim_pt);
        Frame rim_frame;
        rim_frame.id = 1;
        rim_frame.f = f;
        rim_frame.reset_matches();
        rim_frame.mps[0] = &rim_pt;
        center_frame.reset_matches();
        EXPECT(matcher.search_by_projection(center_frame, rim_frame, 7.0) == 1 && center_frame.mps[0] == &rim_pt);
    }

    // Check the search ellipse against the forward model at a non-axis-aligned ray.
    const Mat3 rotation = so3_exp(Vec3(-std::sin(0.6), std::cos(0.6), 0) * (80 * M_PI / 180));
    for (int j = 0; j < 2; j++) {
        Vec3 dx = Vec3::Zero();
        dx[j] = 0.01 / (j == 0 ? c.fx : c.fy);
        const Vec2 plus = cam.project_distorted(rotation * (Vec3::UnitZ() + dx));
        const Vec2 minus = cam.project_distorted(rotation * (Vec3::UnitZ() - dx));
        EXPECT((q.inverse * (plus - minus) / 0.02 - Vec2::Unit(j)).norm() < 1e-4);
    }
    // Rebuild as on map load. Every point must be reachable at its own detection octave.
    Features restored = *f;
    build_features_grid(&restored, cam);
    for (int i = 0; i < (int)restored.size(); i++) {
        const Vec2 pixel = restored.grid_point(i);
        const int level = restored.kps[i].octave;
        EXPECT(level >= 0 && level < (int)pyr.s.size());
        restored.in_area(pixel.x(), pixel.y(), 0.1, &hits, level, level);
        EXPECT(std::find(hits.begin(), hits.end(), i) != hits.end());
    }
    p.kb4_spherical_patch = false;
    p.kb4_match = true;
    const auto control = extract_gftt(rim.first, cam, p, {{0, 0}, rim.second}, &indices);
    EXPECT(control->raw_grid && control->size() > 0);
    if (control->size() > 0) {
        EXPECT(control->kps[0].octave == f->kps[0].octave);
        EXPECT(control->kps[0].pt == f->kps[0].pt);
    }
}

// 9. cam_kernel (own pure-cmath Radtan & KB4 vs OpenCV + round-trip)
// ----------------------------------------------------------------------------
void test_cam()
{
    auto eval_model = [](CamModel model, int w, int h, double fx, double fy, double cx, double cy,
                         const double d[4], double x0, double x1, double y0, double y1,
                         double *out_vs_cv, double *out_rt, double *out_lut_err) {
        Camera c;
        c.model = model;
        c.width = w;
        c.height = h;
        c.fx = fx;
        c.fy = fy;
        c.cx = cx;
        c.cy = cy;
        for (int i = 0; i < 4; i++) c.d[i] = d[i];
        c.T_bc[0] = c.T_bc[5] = c.T_bc[10] = c.T_bc[15] = 1.0;

        PinholeCamera cam_cv, cam_own;
        cam_cv.init(c, "opencv");
        cam_own.init(c, "own");

        std::vector<cv::KeyPoint> kps;
        kps.reserve(25);
        for (int gy = 0; gy < 5; gy++) {
            for (int gx = 0; gx < 5; gx++) {
                const float x = (float)(x0 + (x1 - x0) * gx / 4.0);
                const float y = (float)(y0 + (y1 - y0) * gy / 4.0);
                kps.emplace_back(x, y, 1.0f);
            }
        }

        const std::vector<Vec2> u_cv = cam_cv.undistort(kps);
        const std::vector<Vec2> u_own = cam_own.undistort(kps);
        EXPECT(u_cv.size() == kps.size() && u_own.size() == kps.size());

        double max_vs_cv = 0.0;
        double max_rt = 0.0;
        bool all_finite = true;
        for (size_t i = 0; i < kps.size(); i++) {
            if (!u_cv[i].allFinite() || !u_own[i].allFinite()) {
                all_finite = false;
                continue;
            }
            max_vs_cv = std::max(max_vs_cv, (u_own[i] - u_cv[i]).norm());
            const Vec2 n = cam_own.normalize(u_own[i]);
            const Vec2 pt_rt = cam_own.project_distorted(Vec3(n.x(), n.y(), 1.0));
            const Vec2 pt_orig((double)kps[i].pt.x, (double)kps[i].pt.y);
            max_rt = std::max(max_rt, (pt_rt - pt_orig).norm());
        }
        EXPECT(all_finite);
        // Note: OpenCV cv::undistortPoints uses 5 fixed-point iters (~0.56 px corner residual on EuRoC k1=-0.28),
        // whereas our 20-iter analytic Newton reaches 1.2e-4 px round-trip error.
        EXPECT(max_vs_cv < (c.model == CamModel::KB4 ? 1e-2 : 1.0));
        EXPECT(max_rt < 1e-3);
        *out_vs_cv = max_vs_cv;
        *out_rt = max_rt;

        if (out_lut_err) {
            PinholeCamera cam_lut;
            cam_lut.init(c, "own", true);
            std::vector<cv::KeyPoint> kps_lut = kps;
            kps_lut.emplace_back(30.0f, (float)cy, 1.0f);
            kps_lut.emplace_back((float)(w - 30), (float)cy, 1.0f);
            kps_lut.emplace_back((float)cx, 30.0f, 1.0f);
            kps_lut.emplace_back((float)cx, (float)(h - 30), 1.0f);
            const std::vector<Vec2> u_exact = cam_own.undistort(kps_lut);
            const std::vector<Vec2> u_lut = cam_lut.undistort(kps_lut);
            EXPECT(u_exact.size() == kps_lut.size() && u_lut.size() == kps_lut.size());
            double max_lut = 0.0;
            bool lut_finite = true;
            for (size_t i = 0; i < kps_lut.size(); i++) {
                if (!u_exact[i].allFinite() || !u_lut[i].allFinite()) {
                    lut_finite = false;
                    continue;
                }
                max_lut = std::max(max_lut, (u_lut[i] - u_exact[i]).norm());
            }
            EXPECT(lut_finite);
            EXPECT(max_lut < 5e-3);
            *out_lut_err = max_lut;
        }
    };

    const double d_radtan[4] = {-0.28340811, 0.07395907, 0.00019359, 1.76187114e-05};
    double radtan_vs_cv = 0.0, radtan_rt = 0.0;
    eval_model(CamModel::Radtan, 752, 480, 458.654, 457.296, 367.215, 248.375, d_radtan, 60.0, 690.0, 50.0, 430.0,
               &radtan_vs_cv, &radtan_rt, nullptr);

    const double d_kb4[4] = {-0.008, 0.045, -0.042, 0.008};
    double kb4_vs_cv = 0.0, kb4_rt = 0.0, kb4_lut_err = 0.0;
    eval_model(CamModel::KB4, 848, 800, 285.7, 285.7, 420.0, 400.0, d_kb4, 120.0, 720.0, 120.0, 680.0,
               &kb4_vs_cv, &kb4_rt, &kb4_lut_err);

    std::printf("9 cam_kernel: radtan(vs_cv=%.2e, rt=%.2e px), kb4(vs_cv=%.2e, rt=%.2e px, kb4_lut_err=%.2e px)\n",
                radtan_vs_cv, radtan_rt, kb4_vs_cv, kb4_rt, kb4_lut_err);
}

// ----------------------------------------------------------------------------
// 10. pnp_kernel (Lambda Twist P3P + deterministic 6-DoF MSAC RANSAC)
// ----------------------------------------------------------------------------
void test_pnp()
{
    // Test A: minimal P3P Lambda Twist on 3 synthetic 3D points
    const SE3 T_gt(so3_exp(Vec3(0.2, -0.35, 0.15)), Vec3(0.4, -0.25, 0.6));
    const SE3 T_gt_inv = T_gt.inv();
    const Vec3 Xc_p3p[3] = {Vec3(-1.2, -0.8, 3.5), Vec3(1.4, -0.5, 4.2), Vec3(0.1, 1.3, 3.8)};
    double y[3][3], x[3][3];
    for (int i = 0; i < 3; i++) {
        const Vec3 dir = Xc_p3p[i].normalized();
        const Vec3 Xw = T_gt_inv * Xc_p3p[i];
        for (int c = 0; c < 3; c++) {
            y[i][c] = dir[c];
            x[i][c] = Xw[c];
        }
    }
    double Rs[4][9], ts[4][3];
    const int ns = kern::p3p_lambda_twist(y, x, Rs, ts);
    double p3p_rot = 1e9, p3p_t = 1e9;
    for (int s = 0; s < ns; s++) {
        const Mat3 R_s = get_mat(Rs[s]);
        const Vec3 t_s(ts[s][0], ts[s][1], ts[s][2]);
        const double r_err = rot_diff(R_s, T_gt.R);
        const double t_err = (t_s - T_gt.t).norm();
        if (r_err + t_err < p3p_rot + p3p_t) {
            p3p_rot = r_err;
            p3p_t = t_err;
        }
    }
    EXPECT(ns >= 1 && p3p_rot < 1e-6 && p3p_t < 1e-6);

    // Test B: deterministic 6-DoF P3P + MSAC RANSAC (50 inliers @ 0.5 px noise + 30 gross outliers)
    kern::PnpParams params;
    params.fx = 600.0;
    params.fy = 600.0;
    params.cx = 376.0;
    params.cy = 240.0;
    params.reproj_px = 4.0;
    params.min_depth = 0.05;
    params.max_iters = 200;
    params.min_inliers = 15;
    params.rng_seed = 0x123456789ABCDEF0ULL;

    const SE3 T_true(so3_exp(Vec3(-0.18, 0.25, -0.12)), Vec3(-0.3, 0.15, 0.4));
    const SE3 T_true_inv = T_true.inv();

    std::mt19937 rng(1019);
    std::uniform_real_distribution<double> Uu(40.0, 712.0), Uv(40.0, 440.0), Uz(0.8, 1.8);
    std::normal_distribution<double> N01(0.0, 1.0);
    std::uniform_real_distribution<double> Uang(0.0, 2.0 * M_PI), Umag(40.0, 120.0);

    constexpr int kTotal = 80;
    constexpr int kInliers = 50;
    std::vector<kern::PnpObs> obs(kTotal);
    for (int i = 0; i < kTotal; i++) {
        const double u_id = Uu(rng), v_id = Uv(rng), z = Uz(rng);
        const Vec3 Xc((u_id - params.cx) / params.fx * z, (v_id - params.cy) / params.fy * z, z);
        const Vec3 Xw = T_true_inv * Xc;
        for (int c = 0; c < 3; c++) obs[i].X[c] = Xw[c];
        if (i < kInliers) {
            obs[i].u = u_id + 0.5 * N01(rng);
            obs[i].v = v_id + 0.5 * N01(rng);
        } else {
            const double ang = Uang(rng), mag = Umag(rng);
            obs[i].u = u_id + mag * std::cos(ang);
            obs[i].v = v_id + mag * std::sin(ang);
        }
    }

    double R1[9] = {}, t1[3] = {}, R2[9] = {}, t2[3] = {};
    std::vector<uint8_t> inl1(kTotal, 0), inl2(kTotal, 0);
    const int n_inl1 = kern::pnp_ransac_6dof(obs.data(), kTotal, params, R1, t1, inl1.data());
    const int n_inl2 = kern::pnp_ransac_6dof(obs.data(), kTotal, params, R2, t2, inl2.data());

    const Mat3 R_est = get_mat(R1);
    const Vec3 t_est(t1[0], t1[1], t1[2]);
    const double ransac_rot = rot_diff(R_est, T_true.R);
    const double ransac_t = (t_est - T_true.t).norm();

    int false_inl = 0;
    for (int i = kInliers; i < kTotal; i++) false_inl += inl1[i];

    EXPECT(n_inl1 >= 45);
    EXPECT(false_inl == 0);
    EXPECT(ransac_rot < 5e-3);
    EXPECT(ransac_t < 5e-3);
    EXPECT(n_inl1 == n_inl2);
    EXPECT(std::memcmp(R1, R2, sizeof(R1)) == 0);
    EXPECT(std::memcmp(t1, t2, sizeof(t1)) == 0);
    EXPECT(inl1 == inl2);

    std::printf("10 pnp_kernel: p3p(rot=%.2e, t=%.2e), ransac(inl=%d/50, rot=%.2e, t=%.2e)\n",
                p3p_rot, p3p_t, n_inl1, ransac_rot, ransac_t);
}

// ----------------------------------------------------------------------------
// 11. ba_dogleg (Powell Dogleg trust-region vs LM in float32)
// ----------------------------------------------------------------------------
void test_ba_dogleg()
{
    const ArcScene sc = build_arc_scene();
    kern::KProblem P;
    P.fx = sc.cam.fx, P.fy = sc.cam.fy, P.cx = sc.cam.cx, P.cy = sc.cam.cy;
    P.huber = std::sqrt(5.991), P.point_dim = 3;
    for (int k = 0; k < 6; k++) P.cams.push_back(make_kcam(sc.T_init[k], k >= 2 ? 1 : 0));
    for (const Vec3 &X : sc.X_init) {
        kern::KPoint kp;
        kp.X[0] = X.x(), kp.X[1] = X.y(), kp.X[2] = X.z();
        P.pts.push_back(kp);
    }
    for (const auto &o : sc.obs) P.obs.push_back({o.pt, o.cam, o.u.x(), o.u.y(), 1.0, 1});

    kern::KOptions ko_lm, ko_dl;
    ko_lm.max_iters = 10;
    ko_dl = ko_lm;
    ko_dl.dogleg = true;
    kern::KProblem Plm = P, Pdl = P;
    const kern::KResult r_lm = kern::ba_solve<float>(Plm, ko_lm);
    const kern::KResult r_dl = kern::ba_solve<float>(Pdl, ko_dl);

    double max_c_diff = 0.0;
    for (int k = 2; k < 6; k++) {
        max_c_diff = std::max(max_c_diff, (kcam_to_se3(Pdl.cams[k]).center() - kcam_to_se3(Plm.cams[k]).center()).norm());
    }
    const double cost_rel = std::abs(r_dl.cost1 - r_lm.cost1) / std::max(1.0, r_lm.cost1);

    EXPECT(r_lm.usable);
    EXPECT(r_dl.usable);
    EXPECT(cost_rel < 1e-3);
    EXPECT(max_c_diff < 1e-3);

    std::printf("11 ba_dogleg: cost_rel=%.2e, c_diff=%.2e m, it=%d/%d, arena=%zu B\n",
                cost_rel, max_c_diff, r_dl.iterations, r_lm.iterations, r_dl.arena_bytes);

    // full-space trust region (points inside the radius)
    kern::KOptions ko_fu = ko_dl;
    ko_fu.dl_full = true, ko_fu.dl_rej_raise = 0, ko_fu.max_iters = 20;
    kern::KProblem Pfu = P;
    const kern::KResult r_fu = kern::ba_solve<float>(Pfu, ko_fu);
    double fu_c_diff = 0.0;
    for (int k = 2; k < 6; k++)
        fu_c_diff = std::max(fu_c_diff, (kcam_to_se3(Pfu.cams[k]).center() - kcam_to_se3(Plm.cams[k]).center()).norm());
    const double fu_rel = std::abs(r_fu.cost1 - r_lm.cost1) / std::max(1.0, r_lm.cost1);
    EXPECT(r_fu.usable);
    EXPECT(fu_rel < 1e-3);
    EXPECT(fu_c_diff < 1e-3);
    std::printf("11 ba_dogleg full: cost_rel=%.2e, c_diff=%.2e m, it=%d (ok %d, GN/B/SD %d/%d/%d)\n", fu_rel, fu_c_diff, r_fu.iterations,
                r_fu.successful, r_fu.dl[1], r_fu.dl[2], r_fu.dl[3]);

    // small initial radius forces Cauchy / blended steps (exact model => rho ~ 1 near the solution)
    kern::KOptions ko_fs = ko_fu;
    ko_fs.dl_init = 2, ko_fs.dl_init_radius = 0.05, ko_fs.max_iters = 60;
    ko_fs.dl_trace = std::getenv("LS_DL_TRACE") != nullptr;
    kern::KProblem Pfs = P;
    const kern::KResult r_fs = kern::ba_solve<float>(Pfs, ko_fs);
    const double fs_rel = std::abs(r_fs.cost1 - r_lm.cost1) / std::max(1.0, r_lm.cost1);
    EXPECT(r_fs.usable);
    EXPECT(r_fs.dl[2] + r_fs.dl[3] > 0);
    EXPECT(fs_rel < 1e-3);
    std::printf("11 ba_dogleg full r0=0.05: cost_rel=%.2e, it=%d (ok %d, GN/B/SD %d/%d/%d, rej<0 %d)\n", fs_rel, r_fs.iterations, r_fs.successful,
                r_fs.dl[1], r_fs.dl[2], r_fs.dl[3], r_fs.dl[6]);
}

void test_svo_align()
{
    // Synthetic textured plane at z=2.0m viewed by pinhole cam (320x240, fx=fy=240).
    // Apply known 6-DoF motion + 1.4x brightness gain + 3x3 box blur on cur image and verify recovery.
    const int W = 320, H = 240;
    const double fx = 240.0, fy = 240.0, cx = 160.0, cy = 120.0;
    auto tex = [](double X, double Y) -> double {
        double v = 128.0 + 45.0 * std::sin(3.5 * X) * std::cos(3.2 * Y)
                 + 35.0 * std::sin(7.1 * X + 5.3 * Y)
                 + 25.0 * std::cos(11.3 * X - 8.7 * Y);
        return std::max(10.0, std::min(245.0, v));
    };

    const Vec3 w_gt(0.03, -0.04, 0.025);  // ~3.2 deg rotation
    const Vec3 t_gt(0.08, -0.05, 0.04);   // ~0.10 m translation
    const SE3 T_cr_gt(so3_exp(w_gt), t_gt);
    const SE3 T_rc_gt = T_cr_gt.inv();

    std::vector<uint8_t> img_ref((size_t)(W * H)), img_cur_sharp((size_t)(W * H)), img_cur((size_t)(W * H));
    for (int y = 0; y < H; y++) {
        for (int x = 0; x < W; x++) {
            // Ref: ray intersects plane z_ref = 2.0
            const double xr = (x - cx) / fx * 2.0, yr = (y - cy) / fy * 2.0;
            img_ref[y * W + x] = (uint8_t)std::lround(tex(xr, yr));
            // Cur: ray in cur frame transformed to ref frame, intersected with plane z_ref = 2.0
            const Vec3 rc((x - cx) / fx, (y - cy) / fy, 1.0);
            const Vec3 dir_r = T_rc_gt.R * rc;
            const Vec3 o_r = T_rc_gt.t;
            const double s = (2.0 - o_r.z()) / dir_r.z();
            const Vec3 Pr = o_r + s * dir_r;
            const double val = std::min(255.0, 1.4 * tex(Pr.x(), Pr.y()));
            img_cur_sharp[y * W + x] = (uint8_t)std::lround(val);
        }
    }
    // Apply 3x3 box blur to cur image
    for (int y = 0; y < H; y++) {
        for (int x = 0; x < W; x++) {
            int sum = 0, cnt = 0;
            for (int dy = -1; dy <= 1; dy++)
                for (int dx = -1; dx <= 1; dx++) {
                    const int yy = std::max(0, std::min(H - 1, y + dy));
                    const int xx = std::max(0, std::min(W - 1, x + dx));
                    sum += img_cur_sharp[yy * W + xx], cnt++;
                }
            img_cur[y * W + x] = (uint8_t)(sum / cnt);
        }
    }

    kern::KltPyr pref, pcur;
    kern::klt_build_pyr(img_ref.data(), W, H, W, 3, &pref, false);
    kern::klt_build_pyr(img_cur.data(), W, H, W, 3, &pcur, false);

    std::vector<kern::SvoPoint> pts;
    for (int y = 32; y < H - 32; y += 18) {
        for (int x = 32; x < W - 32; x += 18) {
            kern::SvoPoint sp;
            sp.Xr[0] = (float)((x - cx) / fx * 2.0);
            sp.Xr[1] = (float)((y - cy) / fy * 2.0);
            sp.Xr[2] = 2.0f;
            sp.ur = (float)x;
            sp.vr = (float)y;
            sp.Jd[0] = (float)fx;
            sp.Jd[1] = 0.0f;
            sp.Jd[2] = 0.0f;
            sp.Jd[3] = (float)fy;
            pts.push_back(sp);
        }
    }

    struct PinCtx { double fx, fy, cx, cy; } pctx{fx, fy, cx, cy};
    auto proj_cb = [](const void *ctx, const float Xc[3], float *u, float *v) {
        const auto *c = static_cast<const PinCtx *>(ctx);
        *u = (float)(c->fx * Xc[0] / Xc[2] + c->cx);
        *v = (float)(c->fy * Xc[1] / Xc[2] + c->cy);
    };

    double R_est[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    double t_est[3] = {0, 0, 0};
    kern::SvoAlignOptions opt;
    opt.max_level = 3;
    opt.min_level = 1;
    opt.max_iters = 15;
    const kern::SvoAlignResult r = kern::svo_align_pose(pref, pcur, pts.data(), (int)pts.size(), proj_cb, &pctx, R_est, t_est, opt);

    Mat3 Re;
    for (int a = 0; a < 3; a++)
        for (int b = 0; b < 3; b++) Re(a, b) = R_est[3 * a + b];
    const Vec3 te(t_est[0], t_est[1], t_est[2]);
    const double t_err = (te - t_gt).norm();
    const double r_err_deg = std::acos(std::min(1.0, std::max(-1.0, 0.5 * ((Re.transpose() * T_cr_gt.R).trace() - 1.0)))) * 180.0 / M_PI;

    EXPECT(r.ok);
    EXPECT(r.valid_pts >= 50);
    EXPECT(r.rmse1 < r.rmse0);
    EXPECT(t_err < 0.01);      // < 1 cm
    EXPECT(r_err_deg < 0.3);   // < 0.3 deg
    std::printf("12 svo_align (blur+1.4x gain): valid=%d, it=%d, rmse=%.4f->%.4f, t_err=%.4f m, r_err=%.3f deg\n",
                r.valid_pts, r.iters, r.rmse0, r.rmse1, t_err, r_err_deg);
}

// ----------------------------------------------------------------------------
// 13. gba_solve (matrix-free Streaming Schur + Schur-Jacobi PCG) vs Ceres SPARSE_SCHUR
// ----------------------------------------------------------------------------
void test_gba_kernel()
{
    const ArcScene sc = build_arc_scene();
    GbaSnapshot base;
    base.kfs.resize(6);
    for (int k = 0; k < 6; k++) {
        base.kfs[k].id = k;
        base.kfs[k].t = k * 0.5;
        base.kfs[k].T_cw = sc.T_init[k];
        base.kfs[k].T_cw_orig = sc.T_init[k];
        base.kfs[k].fixed = (k == 0);
    }
    base.pts.resize(sc.X_init.size());
    for (size_t i = 0; i < sc.X_init.size(); i++) {
        base.pts[i].id = (long)i;
        base.pts[i].X = sc.X_init[i];
    }
    for (const auto &o : sc.obs) base.obs.push_back({o.cam, o.pt, o.u, 1.0});

    GbaSnapshot s_cer = base, s_f64 = base, s_f32 = base;
    const BaStats r_cer = solve_snapshot_gba(&s_cer, sc.cam, 5.991, 15, 2.0, 0.5, "ceres");
    const BaStats r_f64 = solve_snapshot_gba(&s_f64, sc.cam, 5.991, 15, 2.0, 0.5, "f64");
    const BaStats r_f32 = solve_snapshot_gba(&s_f32, sc.cam, 5.991, 15, 2.0, 0.5, "f32");

    EXPECT(!r_cer.rejected && !r_f64.rejected && !r_f32.rejected);
    double max_c_d_cer = 0.0, max_c_f_d = 0.0;
    for (int k = 1; k < 6; k++) {
        max_c_d_cer = std::max(max_c_d_cer, (s_f64.kfs[k].T_cw.center() - s_cer.kfs[k].T_cw.center()).norm());
        max_c_f_d = std::max(max_c_f_d, (s_f32.kfs[k].T_cw.center() - s_f64.kfs[k].T_cw.center()).norm());
    }
    const double cost_rel_d = std::abs(r_f64.cost1 - r_cer.cost1) / std::max(1.0, r_cer.cost1);
    const double cost_rel_f = std::abs(r_f32.cost1 - r_f64.cost1) / std::max(1.0, r_f64.cost1);

    EXPECT(cost_rel_d < 1e-3);
    EXPECT(max_c_d_cer < 5e-4);
    EXPECT(cost_rel_f < 1e-3);
    EXPECT(max_c_f_d < 1e-3);
    std::printf("13 gba_kernel: cost ceres=%.3f f64=%.3f f32=%.3f, f64_vs_cer(c=%.2e m, cost=%.2e), f32_vs_f64(c=%.2e m, cost=%.2e)\n",
                r_cer.cost1, r_f64.cost1, r_f32.cost1, max_c_d_cer, cost_rel_d, max_c_f_d, cost_rel_f);

    // 4-DoF GBA (world yaw + xyz only): roll/pitch (R * e_z) strictly invariant, f32 matches f64, yaw+xyz recovered
    GbaSnapshot base4 = base;
    for (int k = 1; k < 6; k++) {
        // Start from GT roll/pitch, perturb only world yaw and translation
        const double dyaw = (k % 2 ? 0.03 : -0.025) * k * 0.3;
        const Vec3 dt(0.02 * (k - 2), -0.015 * k, 0.01 * (k - 3));
        base4.kfs[k].T_cw = SE3(sc.T_true[k].R * so3_exp(Vec3(0.0, 0.0, dyaw)), sc.T_true[k].t + dt);
        base4.kfs[k].T_cw_orig = base4.kfs[k].T_cw;
    }
    GbaSnapshot s4_f64 = base4, s4_f32 = base4;
    const BaStats r4_f64 = solve_snapshot_gba(&s4_f64, sc.cam, 5.991, 15, 2.0, 0.5, "f64", 4);
    const BaStats r4_f32 = solve_snapshot_gba(&s4_f32, sc.cam, 5.991, 15, 2.0, 0.5, "f32", 4);
    EXPECT(!r4_f64.rejected && !r4_f32.rejected);
    EXPECT(r4_f64.cost1 < r4_f64.cost0 * 0.2);
    EXPECT(r4_f32.cost1 < r4_f32.cost0 * 0.2);
    double max_g_drift_d = 0.0, max_g_drift_f = 0.0, max_c4_fd = 0.0;
    const Vec3 ez(0.0, 0.0, 1.0);
    for (int k = 1; k < 6; k++) {
        const Vec3 g0 = base4.kfs[k].T_cw.R * ez;
        max_g_drift_d = std::max(max_g_drift_d, (s4_f64.kfs[k].T_cw.R * ez - g0).norm());
        max_g_drift_f = std::max(max_g_drift_f, (s4_f32.kfs[k].T_cw.R * ez - g0).norm());
        max_c4_fd = std::max(max_c4_fd, (s4_f32.kfs[k].T_cw.center() - s4_f64.kfs[k].T_cw.center()).norm());
    }
    const double cost4_rel_f = std::abs(r4_f32.cost1 - r4_f64.cost1) / std::max(1.0, r4_f64.cost1);
    EXPECT(max_g_drift_d < 1e-12);
    EXPECT(max_g_drift_f < 1e-5);
    EXPECT(cost4_rel_f < 1e-3);
    EXPECT(max_c4_fd < 1e-3);
    std::printf("13 gba_kernel 4-DoF: cost0=%.3f f64=%.3f f32=%.3f, g_drift(d=%.2e, f=%.2e), f32_vs_f64(c=%.2e m, cost=%.2e)\n",
                r4_f64.cost0, r4_f64.cost1, r4_f32.cost1, max_g_drift_d, max_g_drift_f, max_c4_fd, cost4_rel_f);
}

}  // namespace

int main()
{
    test_factor_hooks();
    test_pose_solve();
    test_ba_xyz();
    test_ba_invdepth();
    test_ba_vi();
    test_arena();
    test_klt();
    test_feat();
    test_kb4_spherical_brief();
    test_cam();
    test_pnp();
    test_ba_dogleg();
    test_svo_align();
    test_gba_kernel();
    std::printf("%s (%d failures)\n", fails ? "FAILED" : "OK", fails);
    return fails ? 1 : 0;
}
