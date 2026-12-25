#include "vi_init.h"

#include <cmath>

#include <Eigen/Dense>

namespace ls {

namespace {

// tangent basis of a unit vector
Eigen::Matrix<double, 3, 2> tangent(const Vec3 &g)
{
    const Vec3 a = std::abs(g.x()) < 0.9 ? Vec3::UnitX() : Vec3::UnitY();
    const Vec3 b1 = (a - g * g.dot(a)).normalized(), b2 = g.cross(b1);
    Eigen::Matrix<double, 3, 2> B;
    B << b1, b2;
    return B;
}

}  // namespace

ViInitResult vi_init_align(const std::vector<ViInitKf> &kfs, const SE3 &T_bc, const std::vector<ImuSample> &imu,
                           const ViInitOptions &o)
{
    ViInitResult res;
    const int n = (int)kfs.size();
    if (n < 3) return res;
    const Mat3 R_cb = T_bc.R.transpose();
    const Vec3 p_cb = -R_cb * T_bc.t;  // body origin in the camera frame
    std::vector<Mat3> Rb(n);           // R_wb (visual world)
    std::vector<Vec3> c(n), a(n);      // camera centre (visual scale), lever arm R_wc p_cb (metric)
    for (int k = 0; k < n; k++) {
        const Mat3 R_wc = kfs[k].T_cw.R.transpose();
        Rb[k] = R_wc * R_cb;
        c[k] = kfs[k].T_cw.center();
        a[k] = R_wc * p_cb;
    }
    std::vector<ImuPreint> pre(n - 1);
    auto integrate_all = [&](const Vec3 &bg) {
        for (int k = 0; k + 1 < n; k++)
            if (!preintegrate(imu, kfs[k].t, kfs[k + 1].t, Vec3::Zero(), bg, o.noise, &pre[k])) return false;
        return true;
    };
    // 1. gyro bias
    Vec3 bg = (o.bg_known || o.bg_prior_sigma > 0.0) ? o.bg0 : Vec3::Zero();
    if (!integrate_all(bg)) return res;
    for (int it = 0; it < (o.bg_known ? 0 : o.bg_iters); it++) {
        Mat3 A = Mat3::Zero();
        Vec3 b = Vec3::Zero();
        for (int k = 0; k + 1 < n; k++) {
            const Vec3 r = so3_log(pre[k].dR.transpose() * Rb[k].transpose() * Rb[k + 1]);
            const Mat3 &J = pre[k].J_R_bg;  // r(bg + d) ~ r - J d
            A += J.transpose() * J;
            b += J.transpose() * r;
        }
        if (o.bg_prior_sigma > 0.0) {
            const double w2 = 1.0 / (o.bg_prior_sigma * o.bg_prior_sigma);
            A += w2 * Mat3::Identity();
            b -= w2 * (bg - o.bg0);
        }
        const Vec3 d = A.ldlt().solve(b);
        if (!d.allFinite()) return res.status = -2, res;
        bg += d;
        if (!integrate_all(bg)) return res;
    }
    res.bg = bg;
    {
        double se = 0;
        for (int k = 0; k + 1 < n; k++) se += so3_log(pre[k].dR.transpose() * Rb[k].transpose() * Rb[k + 1]).squaredNorm();
        res.rot_rms_deg = std::sqrt(se / (n - 1)) * 180.0 / M_PI;
    }
    if (bg.norm() > o.max_bg) return res.status = -4, res;

    // 2./3. velocities, gravity (3 free, then 2-DoF tangent), scale
    const int nv = 3 * n;
    double s_sig = 0.0;  // scale standard deviation of the last solve (residual variance x (M^T M)^-1)
    auto solve = [&](bool refine, const Vec3 &gdir, Eigen::VectorXd *x, double *cond, double *dv_rms, double *dp_rms, bool gfix = false) {
        const bool wba = refine && o.estimate_ba;
        const int ng = gfix ? 0 : refine ? 2 : 3;
        const int ns = o.scale_known ? 0 : 1;
        const int is = nv + ng, iba = is + ns, N = iba + (wba ? 3 : 0);
        const int n_prior = (wba && o.ba_prior_sigma > 0) ? 3 : 0;
        const Eigen::Matrix<double, 3, 2> B = tangent(gdir);
        Eigen::MatrixXd M = Eigen::MatrixXd::Zero(6 * (n - 1) + n_prior, N);
        Eigen::VectorXd y = Eigen::VectorXd::Zero(6 * (n - 1) + n_prior);
        for (int k = 0; k + 1 < n; k++) {
            const double dt = pre[k].dt;
            const Mat3 Rit = Rb[k].transpose();
            const int r0 = 6 * k;
            // dv: R_i^T (v_j - v_i + G dt) = dv
            M.block<3, 3>(r0, 3 * k) = -Rit;
            M.block<3, 3>(r0, 3 * (k + 1)) = Rit;
            Mat3 MG = Rit * dt;
            y.segment<3>(r0) = pre[k].dv;
            if (wba) M.block<3, 3>(r0, iba) = -pre[k].J_v_ba;  // dv + J_v_ba b_a
            if (gfix) {
                y.segment<3>(r0) -= MG * gdir * o.g_norm;
            } else if (refine) {
                M.block<3, 2>(r0, nv) = MG * B;
                y.segment<3>(r0) -= MG * gdir * o.g_norm;
            } else {
                M.block<3, 3>(r0, nv) = MG;
            }
            // dp: R_i^T (s (c_j - c_i) + (a_j - a_i) - v_i dt + G dt^2 / 2) = dp
            M.block<3, 3>(r0 + 3, 3 * k) = -Rit * dt;
            MG = Rit * (0.5 * dt * dt);
            if (o.scale_known) {
                y.segment<3>(r0 + 3) = pre[k].dp - Rit * (a[k + 1] - a[k]) - Rit * (o.scale0 * (c[k + 1] - c[k]));
            } else {
                M.block<3, 1>(r0 + 3, is) = Rit * (c[k + 1] - c[k]);
                y.segment<3>(r0 + 3) = pre[k].dp - Rit * (a[k + 1] - a[k]);
            }
            if (wba) M.block<3, 3>(r0 + 3, iba) = -pre[k].J_p_ba;
            if (gfix) {
                y.segment<3>(r0 + 3) -= MG * gdir * o.g_norm;
            } else if (refine) {
                M.block<3, 2>(r0 + 3, nv) = MG * B;
                y.segment<3>(r0 + 3) -= MG * gdir * o.g_norm;
            } else {
                M.block<3, 3>(r0 + 3, nv) = MG;
            }
        }
        // unweighted, as VINS-Mono: whitening by the preintegration covariance alone let the dp
        // rows of short keyframe gaps (cov ~ dt^3) dominate and ignored the visual pose error
        // (scale error p50 up to 76 % on V2_03, results/M3/vi_init.md)
        if (n_prior > 0) M.block<3, 3>(6 * (n - 1), iba) = (1.0 / o.ba_prior_sigma) * Mat3::Identity();
        Eigen::JacobiSVD<Eigen::MatrixXd> svd(M, Eigen::ComputeThinU | Eigen::ComputeThinV);
        const auto &sv = svd.singularValues();
        *cond = sv[sv.size() - 1] > 0 ? sv[0] / sv[sv.size() - 1] : 1e30;
        *x = svd.solve(y);
        const Eigen::VectorXd e = M * *x - y;
        double sv2 = 0, sp2 = 0;
        for (int k = 0; k + 1 < n; k++) sv2 += e.segment<3>(6 * k).squaredNorm(), sp2 += e.segment<3>(6 * k + 3).squaredNorm();
        *dv_rms = std::sqrt(sv2 / (n - 1)), *dp_rms = std::sqrt(sp2 / (n - 1));
        s_sig = 0.0;
        if (ns && M.rows() > N && sv[sv.size() - 1] > 0) {
            const double s2 = e.squaredNorm() / double(M.rows() - N);
            const auto &V = svd.matrixV();
            double q = 0.0;
            for (int k = 0; k < (int)sv.size(); k++) q += V(is, k) * V(is, k) / (sv[k] * sv[k]);
            s_sig = std::sqrt(s2 * q);
        }
        return x->allFinite();
    };
    Eigen::VectorXd x;
    double cond, dvr, dpr;
    if (o.g_known) {
        const Vec3 gdir = o.G_known.normalized();
        if (!solve(true, gdir, &x, &cond, &dvr, &dpr, true)) return res.status = -2, res;
        res.g_ratio = 1.0;
        res.G = gdir * o.g_norm;
        res.scale = o.scale_known ? o.scale0 : x[nv];
        if (o.estimate_ba) res.ba = x.segment<3>(nv + (o.scale_known ? 0 : 1));
        res.cond = cond, res.dv_rms = dvr, res.dp_rms = dpr, res.scale_sig = s_sig;
        res.v.resize(n);
        for (int k = 0; k < n; k++) res.v[k] = x.segment<3>(3 * k);
        res.R_gw = Eigen::Quaterniond::FromTwoVectors(gdir, Vec3::UnitZ()).toRotationMatrix();
        res.status = res.scale > 0 ? 0 : -5;
        return res;
    }
    if (!solve(false, Vec3::UnitZ(), &x, &cond, &dvr, &dpr)) return res.status = -2, res;
    Vec3 G = x.segment<3>(nv);
    res.g_ratio = G.norm() / o.g_norm;
    if (std::abs(res.g_ratio - 1.0) > o.max_g_ratio_err) return res.status = -3, res;
    Vec3 gdir = G.normalized();
    for (int it = 0; it < o.g_refine_iters; it++) {
        if (!solve(true, gdir, &x, &cond, &dvr, &dpr)) return res.status = -2, res;
        gdir = (gdir * o.g_norm + tangent(gdir) * x.segment<2>(nv)).normalized();
    }
    res.G = gdir * o.g_norm;
    res.scale = o.scale_known ? o.scale0 : x[nv + 2];
    if (o.estimate_ba) res.ba = x.segment<3>(nv + 2 + (o.scale_known ? 0 : 1));
    res.cond = cond, res.dv_rms = dvr, res.dp_rms = dpr, res.scale_sig = s_sig;
    res.v.resize(n);
    for (int k = 0; k < n; k++) res.v[k] = x.segment<3>(3 * k);
    res.R_gw = Eigen::Quaterniond::FromTwoVectors(gdir, Vec3::UnitZ()).toRotationMatrix();
    if (!(res.scale > 0)) return res.status = -5, res;
    res.status = 0;
    return res;
}

}  // namespace ls
